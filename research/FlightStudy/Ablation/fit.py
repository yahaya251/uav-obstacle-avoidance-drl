"""Auxiliary post-selection experiment. Do not change the deployed policy."""
import argparse
from pathlib import Path
import sys, math
HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
LAB = REPO/"isaac_lab"
sys.path[:0] = [str(LAB), str(REPO/"src")]
import escape_train as train
from escape_protocol import sha, DT, HORIZON, SEEDS

def demonstrations(bank, device, learner=None, beta=1., *, long_route, duplicate):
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
            height = spec.get("half_width_m",1.2)+(1.60 if long_route else 1.48)
            def wp(east,north):
                return (x+east*c-north*s,y+east*s+north*c)
            turn = -1.55 if long_route else -1.40
            pts = [wp(turn,0.),wp(turn,height),wp(spec.get("depth_m",2.4)+.50,height),goal]
        elif row["family"] == "staggered":
            a, b, last = row["obstacles"]
            height = max(a[1]+a[2], last[1]+last[2])+1.20
            pts = [(a[0]-1.52,height), (last[0]+.78,height), goal, goal]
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
    via = torch.tensor([r["family"] in ("u_trap","u_stress","single_obstacle","staggered") for r in bank],device=device)
    features, labels, mask, follow = [], [], [], []
    ushape = torch.tensor([r["family"] in ("u_trap","u_stress") for r in bank],device=device)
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
        follow.append((phase>=2) & ushape)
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
    xy = torch.cat((torch.stack(features),torch.stack(labels)),dim=-1)
    # One extra copy of the post-turn segment teaches the long free-space leg.
    # The fixed trainer perturbs velocity inputs, not target labels.
    tail = (good & torch.stack(follow)) if duplicate else torch.zeros_like(good)
    data = torch.cat([xy[good],xy[tail]],dim=0).cpu()
    report = {r["id"]:int(n) for r,n in zip(bank,(good.sum(dim=0)+tail.sum(dim=0)).cpu().tolist(),strict=True)}
    if not all(report[r["id"]] for r in bank if r["family"] in ("u_trap","u_stress")):
        raise RuntimeError("Teacher failed a training U")
    return data,report



if __name__=="__main__":
    import functools
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--seed",type=int,choices=SEEDS,required=True)
    p.add_argument("--cell",choices=("long1","long2","short1"),required=True)
    args=p.parse_args()
    args.control=False
    args.device="cuda:0"
    pinned=HERE.parent/"Policy/train.py"
    if sha(pinned)!="78b7c9c5f3eeceedee304c1758559634745dd8bc36cde15cfdb9a5c3b76801f4":raise ValueError("Wrong registered teacher")
    if sha(train.__file__)!="5310c4b28a8a01a8ea471b94d25b02ac7c752a291ff9f32f3461527c0acfaad0":
        raise ValueError("Unreviewed base trainer")
    if args.output.parent.name!=args.cell or args.output.name!="seed"+str(args.seed):raise ValueError("Cell mismatch")
    long_route=args.cell.startswith("long")
    duplicate=args.cell.endswith("2")
    train.demonstrations=functools.partial(demonstrations,long_route=long_route,duplicate=duplicate)
    # Kit may exit the Python process before returning from train.run.
    save=train.write_json
    def record(path,meta):
        if path.name=="training.json":
            meta.update(base_trainer_sha256=meta['source'],source=sha(__file__),plan=sha(HERE/"Plan.json"),
                        training_variant=args.cell,teacher_sha256=sha(pinned),deployment=False,selection=False)
        save(path,meta)
    train.write_json=record
    train.run(args)
