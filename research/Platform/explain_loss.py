"""Reproduce the sustained three-sector obstruction and explain terminal holds.

The first 200 layouts are the locked panel from dropout_test.py --fresh. Keep
the full batch even for one failure so the policy and scan reductions match.
The per-tick labels are diagnostic only. They never enter the policy or guard.
"""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from dropout_test import inject, actors, DT, HORIZON, RNG_SEED, sha


def reasons(obs, action, previous, dt, pm):
    """Independently explain a hold from the same decision inputs."""
    ranges = [v*pm.NAV["policy_range_m"] for v in obs[:36]]
    nearest = min(range(36), key=ranges.__getitem__)
    opposite = [(nearest+j) % 36 for j in (17, 18, 19)]
    why = []
    if ranges[nearest] <= pm.HARD_STOP:
        why.append("hard_range")
    if sum(v*v for v in action) <= 1e-16:
        why.append("no_demand")
    if not all(obs[40+j] for j in opposite):
        why.append("unseen_cone")
    if min(ranges[j] for j in opposite) < pm.STOP+pm.RETREAT_BUFFER:
        why.append("narrow_cone")
    if any(r <= pm.STOP+pm.NEAR_BAND and 7 < (j-nearest) % 36 < 29 for j, r in enumerate(ranges)):
        why.append("opposing_hit")
    if not why:
        if pm.retreat(obs, action, previous, dt) != (0., 0.):
            raise ValueError("Hold not reproduced by CPU guard")
        why.append("acceleration")
    return why, nearest, opposite


def explain(study, panel, device):
    from uav_isaac import use_qingyun
    pm = use_qingyun()
    import torch
    from escape_protocol import stress_layout
    from escape_policy import EscapePolicy
    from uav_nav.benchmark.experiment import FAMILIES, make_layout
    from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch

    torch.set_num_threads(1)
    policy = actors(study)["PPO"]
    meta = json.loads((panel/"loss.json").read_bytes())
    if (meta["layout_banks"] != [94000, 95000] or meta["rng_seed"] != RNG_SEED
            or meta["actors"]["PPO"] != sha(policy) or meta["sha256"] != sha(panel/"loss.csv")):
        raise ValueError("Expected an intact post-selection panel and matching actor")
    with (panel/"loss.csv").open(encoding="ascii", newline="") as f:
        records = [r for r in csv.DictReader(f) if r["method"] == "PPO" and r["condition"] == "stuck3"]
    batch = ([make_layout(94000+i, FAMILIES[i % len(FAMILIES)]) for i in range(100)]
             + [stress_layout(95000+i) for i in range(100)])
    n = len(batch)
    if [r["layout"] for r in records] != [x["id"] for x in batch]:
        raise ValueError("Missing or reordered reference rows")
    focus = [j for j,r in enumerate(records) if r["outcome"] == "timeout"]
    geo = PlanarGeometry(batch, device=device)
    ranking = torch.rand((HORIZON, n, 36), generator=torch.Generator().manual_seed(RNG_SEED))[0].to(device)
    actor = EscapePolicy(policy, device)
    actor.reset(n)
    pos = geo.start.clone()
    vel = torch.zeros_like(pos)
    active = torch.ones(n, dtype=torch.bool, device=device)
    steps = torch.zeros_like(active, dtype=torch.int32)
    holds, codes, edits = steps.clone(), steps.clone(), steps.clone()
    low = geo.clearance(pos)
    details = {j:[] for j in focus}
    for tick in range(1, HORIZON+1):
        normal, _ = geo.observe(pos, vel)
        obs = inject(normal, ranking, "stuck3")
        minimum = obs[:, :36].amin(dim=1)*CONFIG.sensor_range
        action = actor.act(obs)
        command, stop = limit_velocity_batch(action, vel, minimum, DT, obs, geo.sector_directions)
        nxt = pos + DT*command*active[:,None]
        for j in focus:
            if stop[j] and active[j]:
                why, k, opposite = reasons(obs[j].tolist(), action[j].tolist(), vel[j].tolist(), DT, pm)
                details[j].append(dict(tick=tick, reasons=why, sector=k, cone=opposite,
                                       observed=[s for s in opposite if obs[j,40+s]],
                                       nearest_m=round(minimum[j].item(), 6),
                                       raw_m_s=[round(x, 5) for x in action[j].tolist()],
                                       position_m=[round(x, 5) for x in pos[j].tolist()]))
        steps += active
        edits += (obs[:,40:] != normal[:,40:]).sum(dim=1).int()*active
        holds += active & stop
        low = torch.minimum(low, geo.clearance(nxt))
        hit = geo.collision(pos, nxt)
        goal = (geo.goal-nxt).norm(dim=1) <= CONFIG.goal_radius
        codes += torch.where(active, torch.where(hit, 2, goal.int()), 0)
        active &= ~goal & ~hit
        pos, vel = nxt, command
        if not active.any():
            break
    for j,r in enumerate(records):
        if ((int(steps[j]), int(holds[j]), int(edits[j]), ("timeout","success","collision")[int(codes[j])])
                != (int(r["steps"]), int(r["hold_steps"]), int(r["changed_flags"]), r["outcome"])
                or abs(low[j].item()-float(r["min_clearance_m"])) > 1e-5):
            raise ValueError(f"Mismatch on {r['layout']}")
    explained = []
    for j in focus:
        events = details[j]
        start = int(ranking[j].argmin())
        row = dict(layout=records[j]["layout"], hidden=[(start+k)%36 for k in (-1,0,1)],
                   holds=len(events), causes=Counter(t for e in events for t in e["reasons"]),
                   first=events[0] if events else None, last=events[-1] if events else None,
                   consecutive_to_horizon=bool(events and events[0]["tick"] + len(events) - 1 == HORIZON))
        explained.append(row)
    return dict(scope="Torch kernel, stuck3 replay only", source=meta["sha256"],
                diagnostic=sha(Path(__file__)), matched=n, timeouts=explained)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=HERE/"Fixtures")
    parser.add_argument("--panel", type=Path, default=HERE/"Fixtures")
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = explain(args.study, args.panel, args.device)
    with args.output.open("x", encoding="ascii", newline="\n") as f:
        f.write(json.dumps(report, indent=2)+"\n")
    print("Reproduced", report["matched"], "sustained-loss trajectories at endpoint level")
    print("Timeouts with hold triggers", [(v["layout"], dict(v["causes"])) for v in report["timeouts"]])
