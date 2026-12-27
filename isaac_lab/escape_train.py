"""Behaviour cloning on the training split followed by unchanged Isaac Lab PPO rewards."""
import argparse
import math
from contextlib import contextmanager
import os
import hashlib
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "src")]
from escape_protocol import DT, HORIZON, RL_STEPS, SEEDS, layouts, sha, check_splits
from run import write_json


@contextmanager
def simulator(bank, seed, device, training=False):
    from isaaclab.app import launch_simulation
    from uav_isaac.env_cfg import UAVEnvCfg
    cfg = UAVEnvCfg()
    cfg.scene.num_envs = len(bank)
    cfg.sim.device, cfg.seed, cfg.layouts = device, seed, tuple(bank)
    cfg.compute_final_obs, cfg.track_episode_outcomes = training, not training
    args = sys.argv
    sys.argv = args[:1]
    if os.environ.get("UAV_ISAAC_PORTABLE_ROOT"):
        sys.argv.extend(["--portable", "--portable-root", str(Path(os.environ["UAV_ISAAC_PORTABLE_ROOT"]).resolve())])
    try:
        with launch_simulation(cfg, {"device":device, "visualizer":"none", "livestream":0}):
            from uav_isaac.env import UAVEnv
            env = UAVEnv(cfg=cfg)
            try:
                if env.max_episode_length != HORIZON or abs(env.step_dt-DT)>1e-8:
                    raise RuntimeError("Control horizon mismatch")
                yield env
            finally:
                env.close()
    finally:
        sys.argv = args


def demonstrations(bank, device, learner=None, beta=1.):
    """Teacher trajectories first. Optionally query labels on non-U learner states."""
    import torch
    from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch
    if any(not (0 <= r["layout_seed"] < 200 or 20000 <= r["layout_seed"] < 20100) for r in bank):
        raise ValueError("Expert data must come from the training pool")
    geo = PlanarGeometry(bank, device=device)
    pos = geo.start.clone()
    vel = torch.zeros_like(pos)
    targets = []
    for row in bank:
        goal = row["goal"]
        if row["family"] in ("u_trap", "u_stress"):
            spec = row.get("stress", {})
            angle = math.radians(spec.get("heading_deg", 0.))
            c, s = math.cos(angle), math.sin(angle)
            a,b = row["obstacles"][-2:]
            x,y = (a[0]+b[0])/2, (a[1]+b[1])/2
            height = spec.get("half_width_m",1.2)+1.6
            def wp(east,north):
                return (x+east*c-north*s,y+east*s+north*c)
            pts = [wp(-1.55,0.),wp(-1.55,height),wp(spec.get("depth_m",2.4)+.45,height),goal]
        elif row["family"] == "single_obstacle":
            x, y, _ = row["obstacles"][0]
            pts = [(x-.35,y+2.20), goal, goal, goal]
        else:
            pts = [goal]*4
        targets.append(pts)
    waypoints = pos.new_tensor(targets)
    index = torch.arange(len(bank),device=device)
    phase = torch.zeros_like(index)
    alive = torch.ones_like(index,dtype=torch.bool)
    arrived = torch.zeros_like(alive)
    via = torch.tensor([r["family"] in ("u_trap","u_stress","single_obstacle") for r in bank],device=device)
    features, labels, mask = [], [], []
    for _ in range(HORIZON):
        obs, minimum = geo.observe(pos,vel)
        delta = waypoints[index,phase]-pos
        phase = (phase+(delta.norm(dim=1)<.32).long()).clamp_max(3)
        delta = waypoints[index,phase]-pos
        guided = delta/delta.norm(dim=1,keepdim=True).clamp_min(.12)
        action = torch.where(via[:,None],guided,geo.apf_action(obs))
        behaviour = action
        if learner is not None:
            proposed = obs.new_tensor(learner.predict(obs.cpu().numpy(),deterministic=True)[0])
            behaviour = beta*action+(1-beta)*proposed
        v, stop = limit_velocity_batch(behaviour, vel, minimum, DT)
        nxt = pos + v*DT
        features.append(obs)
        labels.append(action)
        mask.append(alive)
        hit = geo.collision(pos,nxt)
        reached = (geo.goal-nxt).norm(dim=1)<=CONFIG.goal_radius
        arrived = arrived | (alive & reached & ~hit)
        alive = alive & ~hit & ~reached & ~stop
        pos,vel = nxt,v
        if not alive.any():
            break
    good = torch.stack(mask)
    if learner is None:
        good = good & arrived[None,:]
    data = torch.cat((torch.stack(features)[good],torch.stack(labels)[good]),dim=1).cpu()
    report = {r["id"]:int(n) for r,n in zip(bank,good.sum(dim=0).cpu().tolist(),strict=True)}
    if not all(report[r["id"]] for r in bank if r["family"] in ("u_trap","u_stress")):
        raise RuntimeError("Teacher failed a training U")
    return data,report


def validation(model, bank, device):
    """Fast validation using the exact range, contact, limit and horizon functions."""
    import torch
    from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch
    geo = PlanarGeometry(bank,device=device)
    pos = geo.start.clone()
    vel = torch.zeros_like(pos)
    done = {}
    for step in range(1,HORIZON+1):
        obs, minimum = geo.observe(pos,vel)
        action = obs.new_tensor(model.predict(obs.cpu().numpy(), deterministic=True)[0])
        vel, _ = limit_velocity_batch(action,vel,minimum,DT,obs,geo.sector_directions)
        nxt = pos+vel*DT
        hit = geo.collision(pos,nxt)
        success = ~hit & ((geo.goal-nxt).norm(dim=1)<=CONFIG.goal_radius)
        for i,code in enumerate((success.int()+hit.int()*2).cpu().tolist()):
            key = bank[i]["id"]
            if key not in done and (code or step==HORIZON):
                done[key]=dict(outcome=("timeout","success","collision")[code],steps=step)
        pos=nxt
        if len(done)==len(bank):
            break
    return {"success":sum(r["outcome"]=="success" for r in done.values()),
            "u_success":sum(r["outcome"]=="success" and key.startswith("u_") for key,r in done.items()),
            "episodes":done}


def corrupt_sectors(inputs, gen):
    """BC-only augmentation. Recompute support and ranges as a pair.

    Preserve all blind alarms. A false positive is an additional *capped*
    return in a missing sector. This is an input fault, never a new obstacle.
    """
    import torch
    if inputs.shape[1] != 76:
        return inputs
    ranges, flags = inputs[:, :36], inputs[:, 40:]
    mode = torch.rand((len(inputs), 1), generator=gen)
    rank = torch.rand((len(inputs), 36), generator=gen)
    observed = (flags == 1) & (ranges > 0.)
    # Randomly suppress one to six valid returns, or a contiguous block.
    random_k = torch.randint(1, 7, (len(inputs), 1), generator=gen)
    order = rank.masked_fill(~observed, 2.).argsort(dim=1).argsort(dim=1)
    sparse = (mode < .30) & (order < random_k)
    start = torch.randint(36, (len(inputs), 1), generator=gen)
    block = (torch.arange(36) - start) % 36
    width = torch.randint(2, 7, (len(inputs), 1), generator=gen)
    adjacent = (mode >= .30) & (mode < .48) & (block < width)
    drop = observed & (sparse | adjacent)
    drop &= (flags.sum(dim=1, keepdim=True) > drop.sum(dim=1, keepdim=True))
    # Smear the edge of a blind sector or replace its validity flags. This
    # weakens dependence on a single fixed viewing direction in the teacher.
    absent = flags == 0
    order = rank.masked_fill(~absent, 2.).argsort(dim=1).argsort(dim=1)
    count = torch.randint(1, 5, (len(inputs), 1), generator=gen)
    fill = absent & (((mode >= .48) & (mode < .60) & (order < count)) |
                     ((mode >= .60) & (mode < .65)))
    ranges[drop] = 1.
    flags[drop] = 0.
    flags[fill] = 1.
    return inputs


def pretrain(model, data, seed, epochs=80, lr=.002):
    import torch
    from torch.nn.functional import mse_loss
    x,y = data[:,:-2],data[:,-2:]
    net=model.policy
    params=list(net.mlp_extractor.policy_net.parameters())+list(net.action_net.parameters())
    opt = torch.optim.Adam(params,lr=lr)
    scheduler=torch.optim.lr_scheduler.CosineAnnealingLR(opt,epochs,eta_min=.00012)
    gen=torch.Generator().manual_seed(seed)
    history=[]
    for epoch in range(epochs):
        losses=[]
        for idx in torch.randperm(len(x), generator=gen).split(512):
            inputs=x[idx].clone()
            inputs[:,38:40]+=torch.randn((len(idx),2),generator=gen)*.15
            corrupt_sectors(inputs, gen)
            prediction=net.action_net(net.mlp_extractor.forward_actor(inputs))
            loss=mse_loss(prediction,y[idx])
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(params,1.)
            opt.step()
            losses.append(loss.item()*len(idx))
        scheduler.step()
        history.append(sum(losses)/len(x))
        if (epoch+1)%20==0:
            print("BC epoch",epoch+1,"MSE",history[-1],flush=True)
    return history


def run(args):
    from isaaclab.app import launch_simulation  # load Kit before the learning stack
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from isaaclab_rl.sb3 import Sb3VecEnvWrapper
    torch.set_num_threads(1)
    bank,val=layouts("train"),layouts("validation")
    check_splits({"train":bank,"validation":val})
    output, seed=args.output.resolve(),args.seed
    output.mkdir(parents=True,exist_ok=False)
    start=time.perf_counter()
    augmented = layouts("augmented")
    extra_val = layouts("variation")
    check_splits(dict(train=bank,validation=val,augmented=augmented,variation=extra_val))
    data,report=demonstrations(bank+augmented,args.device)
    initial_digest=hashlib.sha256(data.numpy().tobytes()).hexdigest()
    print("Teacher rows",len(data),"routes",sum(n>0 for n in report.values()),flush=True)
    write_json(output/"examples.json",report)
    write_json(output/"train-layouts.json",bank+augmented)
    write_json(output/"validation-layouts.json",val+extra_val)
    rollout_bank = bank[:64]
    if getattr(args, "qingyun", False):
        # Mix four close-start training cases with a deterministic sample from
        # the wider training distribution. Never use validation/test layouts.
        from uav_isaac import PLATFORM
        from uav_isaac.geometry import PlanarGeometry
        geo = PlanarGeometry(augmented, device=args.device)
        _, minimum = geo.observe(geo.start, torch.zeros_like(geo.start))
        near = [r for r, gap in zip(augmented, minimum.tolist()) if gap <= PLATFORM.STOP]
        rest = [r for r in augmented if r not in near]
        rollout_bank = bank[:48] + near + rest[::8][:16-len(near)]
        if len(rollout_bank) != 64:
            raise RuntimeError("Unexpected coverage curriculum")
        write_json(output/"rollout-layouts.json",rollout_bank)
    with simulator(rollout_bank,seed,args.device,training=True) as env:
        wrapped=Sb3VecEnvWrapper(env)
        # The anchor is a separate supervised update after each PPO train call.
        # Keep it outside the saved SB3 objects. Test inference is stock PPO.
        anchors=[]
        generator=torch.Generator().manual_seed(1000+seed)
        class AnchoredPPO(PPO):
            def train(self):
                super().train()
                if args.control:
                    return
                losses=[]
                for _ in range(16):
                    sample=data[torch.randint(len(data),(512,),generator=generator)]
                    pred=self.policy.action_net(self.policy.mlp_extractor.forward_actor(corrupt_sectors(sample[:,:-2].clone(), generator)))
                    loss=torch.nn.functional.mse_loss(pred,sample[:,-2:])
                    anchor_opt.zero_grad()
                    loss.backward()
                    torch.nn.utils.clip_grad_norm_(actor_weights,1.)
                    anchor_opt.step()
                    losses.append(loss.detach().item())
                anchors.append(sum(losses)/len(losses))
        model=AnchoredPPO("MlpPolicy",wrapped,n_steps=128,batch_size=256,learning_rate=1.5e-5,
                  policy_kwargs={"log_std_init":-1.9,"net_arch":[128,128]},n_epochs=5,device="cpu",seed=seed,verbose=0)
        actor_weights=list(model.policy.mlp_extractor.policy_net.parameters())+list(model.policy.action_net.parameters())
        anchor_opt=torch.optim.Adam(actor_weights,lr=.00004)
        losses=[] if args.control else pretrain(model,data,seed)
        aggregation=[]
        if not args.control:
            original_data=data
            regular=[r for r in bank if r["family"]!="u_trap"]
            for k,beta in enumerate((.6,.30,.12,0.)):
                extra,_=demonstrations(regular,args.device,model,beta)
                aggregation.append(len(extra))
                # Rebalance each pass with the initial supervision to retain the escape behaviour.
                data=torch.cat((original_data,extra))
                losses.extend(pretrain(model,data,seed+k+1,epochs=14,lr=.00045))
                print("Relabelled non-U steps",len(extra),"teacher fraction",beta,flush=True)
        model.save(output/("init.zip" if args.control else "bc.zip"))
        before=validation(model,val,args.device)
        extra_before=validation(model,extra_val,args.device)
        print("Initial validation",before["success"],"of 20; U",before["u_success"],"variation",extra_before["success"],flush=True)
        curve=[]
        class Trace(BaseCallback):
            def _on_step(self):
                return True
            def _on_rollout_end(self):
                curve.append({"step":int(self.num_timesteps),
                              "reward_mean":float(self.model.rollout_buffer.rewards.mean()),
                              "policy_std":float(self.model.policy.log_std.detach().exp().mean())})
                if len(curve)%5==0:
                    print("PPO",seed,"transitions",self.num_timesteps,flush=True)
        # Evaluate the final iterate, never select on a test or demo result.
        start_rl=time.perf_counter()
        model.learn(total_timesteps=RL_STEPS,callback=Trace())
        rl_time=time.perf_counter()-start_rl
        if model.num_timesteps!=RL_STEPS or len(curve)!=37:
            raise RuntimeError("PPO budget mismatch")
        model.save(output/"ppo.zip")
        after=validation(model,val,args.device)
        extra_after=validation(model,extra_val,args.device)
        print("PPO validation",after["success"],"of 20; U",after["u_success"],"variation",extra_after["success"],flush=True)
        digest={p.name:sha(p) for p in sorted(output.iterdir()) if p.is_file()}
        write_json(output/"training.json",dict(status="completed",seed=seed,source=sha(__file__),
                   control=args.control,anchors=anchors,variation_initial=extra_before,variation_ppo=extra_after,
                   protocol=sha(Path(__file__).with_name("escape_protocol.py")), files=digest,device=args.device,
                   examples=sum(report.values()),aggregation=aggregation,examples_sha256=initial_digest,
                   supervised_steps_used=0 if args.control else sum(report.values())+sum(aggregation),
                   anchor_rows=0 if args.control else len(data),anchor_updates_per_rollout=0 if args.control else 16,
                   anchor_lr=anchor_opt.param_groups[0]["lr"],anchor_data_sha256=None if args.control else hashlib.sha256(data.numpy().tobytes()).hexdigest(),
                   teacher_routes=sum(n>0 for n in report.values()),epochs=len(losses),bc_loss=losses,
                   episodes_bc=before,episodes_ppo=after,ppo_curve=curve,rl_steps=model.num_timesteps,
                   n_envs=64,rollout_steps=128,n_epochs=5,learning_rate=float(model.learning_rate),batch_size=256,
                   log_std_init=-1.9,rl_seconds=rl_time,elapsed_seconds=time.perf_counter()-start))
        print("Saved trained seed",seed,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--seed",type=int,choices=SEEDS,required=True)
    parser.add_argument("--device",default="cuda:0")
    parser.add_argument("--control",action="store_true",help="No demonstration updates. Matched PPO settings.")
    run(parser.parse_args())
