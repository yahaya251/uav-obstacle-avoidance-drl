"""Retrain an Isaac Lab PPO actor. Source labels are restricted to training layouts."""
import argparse
from pathlib import Path
import sys, math, json
HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
LAB = REPO/"isaac_lab"
sys.path[:0] = [str(LAB), str(REPO/"src")]
import escape_train as train
from escape_protocol import sha, DT, HORIZON, SEEDS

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
            height = spec.get("half_width_m",1.2)+1.48
            def wp(east,north):
                return (x+east*c-north*s,y+east*s+north*c)
            pts = [wp(-1.40,0.),wp(-1.40,height),wp(spec.get("depth_m",2.4)+.50,height),goal]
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
        v, stop = limit_velocity_batch(behaviour, vel, minimum, DT, obs, geo.sector_directions)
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
    # Jittered labels reflect uncertainty in the measured tracking speed.
    tail = good & torch.stack(follow)
    data = torch.cat([xy[good],xy[tail]],dim=0).cpu()
    report = {r["id"]:int(n) for r,n in zip(bank,(good.sum(dim=0)+tail.sum(dim=0)).cpu().tolist(),strict=True)}
    from uav_isaac import PLATFORM
    if PLATFORM and learner is None:
        # A hold is a failed route. No changes to starting positions or the episode budget.
        _, first = geo.observe(geo.start, torch.zeros_like(geo.start))
        tight = [r["id"] for r, gap in zip(bank, first.cpu().tolist()) if gap <= PLATFORM.STOP]
        missing = {key for key, n in report.items() if not n}
        if missing:
            raise RuntimeError(f"Missing teacher routes {sorted(missing)}")
        print("Recovered training starts inside the soft margin", sorted(tight), flush=True)
    elif not all(report[r["id"]] for r in bank if r["family"] in ("u_trap","u_stress")):
        raise RuntimeError("Teacher failed a training U")
    return data,report



if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--seed",type=int,choices=SEEDS,required=True)
    p.add_argument("--device",default="cuda:0")
    p.add_argument("--qingyun",action="store_true",help="Use the Qingyun-2 training profile")
    args=p.parse_args()
    if args.qingyun:
        from uav_isaac import use_qingyun
        platform=use_qingyun()
    args.control=False
    if sha(train.__file__)!="bf65e4b4a6b465b3fbe979d968c1664617534f359db381e5abab551f40bf38eb":
        raise ValueError("Unreviewed base trainer")
    train.demonstrations=demonstrations
    # Some Kit versions terminate the process in launcher.close(). Attach
    # provenance before the base trainer atomically saves its final receipt.
    save = train.write_json

    def record(path, meta):
        if path.name == "training.json":
            meta.update(base_trainer_sha256=meta['source'],source=sha(__file__),
              training_variant="Post-turn oversampling and upper bypass demonstrations",
              deployment="40D state only, no teacher, layout ID or map input",
              examples_note="Rows after reweighting include a second copy of U phases 2 and 3")
            if args.qingyun:
                meta.update(platform_sha256=platform.SPEC_HASH,platform="Qingyun-2",
                            input_width=platform.OBS_WIDTH,
                            deployment="76D: 36 clipped ranges, 2 goal, 2 velocity, 36 return flags. No map.",
                            training_variant="BC with sector dropout, relabelling, mixed-layout anchored PPO",
                            dropout="BC and anchors: 30% random 1-6, 18% contiguous 2-6, 12% false 1-4, 5% all valid, 35% unchanged",
                            recovery="Shared scan-only outward correction in the soft band",
                            sensor_sha256=sha(platform.ROOT/"mid360_torch.py"),
                            sensor_model_sha256=sha(platform.ROOT/"platform_model.py"),
                            geometry_sha256=sha(LAB/"uav_isaac/geometry.py"),
                            env_sha256=sha(LAB/"uav_isaac/env.py"),
                            env_cfg_sha256=sha(LAB/"uav_isaac/env_cfg.py"),
                            blocked_starts=[k for k,v in json.loads((args.output/"examples.json").read_bytes()).items() if not v])
        save(path, meta)

    train.write_json = record
    train.run(args)
