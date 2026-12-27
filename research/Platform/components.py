"""Paired component diagnostics on two further held-out layout banks.

The post-selection analysis uses the same kinematic functions as the main
rollouts. It does not add Kit, Gazebo or validation episodes.
"""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from mechanisms import layout_banks, DT, HORIZON, sha
from escape_protocol import layouts, stress_layout, SEEDS
from evaluate import sources
from train_components import KIND, require, save
from dropout_test import EXPOSURES, inject
import platform_model as pm

RANK_SEED = 512933
FIX = HERE/"Fixtures"


def banks():
    from uav_nav.benchmark.experiment import FAMILIES, make_layout
    earlier = list(layout_banks().values()) + [
        layouts(k) for k in ("train","augmented","validation","variation")]
    for start in (94000, 96000):
        group = ([make_layout(start+i, FAMILIES[i%len(FAMILIES)]) for i in range(100)]
                 + [stress_layout(start+1000+i) for i in range(100)])
        earlier.append(group)
    flat = [r for view in earlier for r in view]
    require(len({r["layout_seed"] for r in flat}) == len(flat) ==
            len({json.dumps([r[k] for k in ("start","goal","obstacles")]) for r in flat}),
            "Unexpected overlap with an earlier panel")
    return group


def check_training(meta, study):
    winner = json.loads((study/"winner.json").read_bytes())
    expected = {s["seed"]:s["digest"] for s in winner["scores"]}
    require(set(meta) == set(map(str, SEEDS)), "Expected three paired seeds")
    for seed in SEEDS:
        m = meta[str(seed)]
        require(m["seed"] == seed and m["source"] == expected[seed] and
                m["code"] == sources() and m["platform"] == pm.SPEC_HASH and
                m["script"] == sha(HERE/"train_components.py") and not m["selection"], "Component receipt")
        require(m["anchor_steps"] == m["clamped_anchors"] == m["combined_anchors"] == 592
                and m["clamped_steps"] == m["ppo_steps"] == m["combined_steps"] == 303104
                and m["baseline"]["examples"] == m["clamped"]["examples"]
                and m["baseline"]["initialisation"] == m["clamped"]["initialisation"]
                and not m["baseline"]["clamped"] and m["clamped"]["clamped"], "Unpaired settings")
        require(set(m["policies"]) == set(KIND) and len(set(m["policies"].values())) == len(KIND),
                "Unmatched or duplicated models")
        if seed == winner["seed"]:
            require(winner["model_sha256"] == m["checkpoint"]["ppo.zip"], "Deployed model mismatch")


def generate(directory, study, out, device):
    from uav_isaac import use_qingyun
    use_qingyun()
    import torch
    from escape_policy import EscapePolicy
    from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch

    torch.set_num_threads(1)
    meta = {str(s):json.loads((directory/f"seed{s}"/"component.json").read_bytes()) for s in SEEDS}
    check_training(meta, study)
    bank = banks()
    geo = PlanarGeometry(bank, device=device)
    noise = torch.rand((HORIZON, len(bank), 36), generator=torch.Generator().manual_seed(RANK_SEED)).to(device)
    rows = []
    for seed in SEEDS:
        for kind in KIND:
            path = directory/f"seed{seed}"/f"{kind}.json"
            require(sha(path) == meta[str(seed)]["policies"][kind], "Changed model")
            policy = EscapePolicy(path, device)
            policy.reset(len(bank))
            for mode in EXPOSURES:
                pos = geo.start.clone()
                vel = torch.zeros_like(pos)
                active = torch.ones(len(bank), device=device, dtype=torch.bool)
                steps = torch.zeros_like(active, dtype=torch.int32)
                code, held, changed = steps.clone(), steps.clone(), steps.clone()
                low = geo.clearance(pos)
                for tick in range(HORIZON):
                    normal, _ = geo.observe(pos, vel)
                    obs = inject(normal, noise[0 if mode == "stuck3" else tick], mode)
                    minimum = obs[:, :36].amin(dim=1)*CONFIG.sensor_range
                    state = obs.clone()
                    if kind == "clamped":
                        state[:,40:] = 1.
                    action = policy.act(state)
                    vel, stop = limit_velocity_batch(action, vel, minimum, DT, obs, geo.sector_directions)
                    nxt = pos + DT*vel*active[:,None]
                    steps += active
                    held += active & stop
                    changed += (normal[:,40:] != obs[:,40:]).sum(dim=1).int()*active
                    low = torch.minimum(low, geo.clearance(nxt))
                    hit = geo.collision(pos, nxt)
                    goal = (geo.goal-nxt).norm(dim=1) <= CONFIG.goal_radius
                    code += torch.where(active, torch.where(hit, 2, goal.int()), 0)
                    active &= ~hit & ~goal
                    pos = nxt
                    if not active.any():
                        break
                labels = ("timeout", "success", "collision")
                for b, pts in zip(bank, torch.stack([steps, held, changed, code, low], dim=1).tolist(), strict=True):
                    duration, stops, edits, terminal, gap = pts
                    rows.append(dict(seed=seed, model=kind, layout=b["id"], condition=mode,
                                     steps=int(duration), outcome=labels[int(terminal)], hold_steps=int(stops),
                                     changed_flags=int(edits), min_clearance_m=round(gap,5)))
                print(seed, kind, mode, torch.bincount(code, minlength=3).tolist(), flush=True)
    out.mkdir(exist_ok=False, parents=True)
    with (out/"components.csv").open("x", newline="", encoding="ascii") as file:
        writer = csv.DictWriter(file, fieldnames=tuple(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    save(out/"components.json", dict(scope="Post-selection Torch checks", sha256=sha(out/"components.csv"),
         seed=RANK_SEED, code=sha(__file__), exposure=sha(HERE/"dropout_test.py"), training=meta))


def check(out, study):
    import math
    panel = json.loads((out/"components.json").read_bytes())
    require(panel["code"] == sha(__file__) and panel["exposure"] == sha(HERE/"dropout_test.py")
            and panel["seed"] == RANK_SEED and panel["sha256"] == sha(out/"components.csv"),
            "Changed component panel")
    check_training(panel["training"], study)
    bank = banks()
    with (out/"components.csv").open(encoding="ascii", newline="") as file:
        rows = list(csv.DictReader(file))
    keys = [(int(r["seed"]), r["model"], r["condition"], r["layout"]) for r in rows]
    require(len(keys) == 21000 and keys == [(s,m,k,b["id"]) for s in SEEDS for m in KIND
                                          for k in EXPOSURES for b in bank], "Incomplete component check")
    for r in rows:
        t = int(r["steps"])
        limit = 0 if r["condition"] == "original" else int(r["condition"][-1])
        require(1 <= t <= HORIZON and 0 <= int(r["hold_steps"]) <= t and
                0 <= int(r["changed_flags"]) <= limit*t and math.isfinite(float(r["min_clearance_m"])) and
                r["outcome"] in ("success","collision","timeout") and
                (r["outcome"] != "timeout" or t == HORIZON), "Invalid component trial")
    print("Verified 21,000 kernel trials from 200 distinct layouts, 5 variants, 3 seeds and 7 conditions.")
    for mode in EXPOSURES:
        hits = Counter((r["model"],int(r["seed"])) for r in rows if r["condition"] == mode and r["outcome"] == "success")
        print(mode, {k:[hits[k,s] for s in SEEDS] for k in KIND})


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--study", type=Path, default=FIX)
    p.add_argument("--trained", type=Path)
    p.add_argument("--output", type=Path, default=FIX)
    p.add_argument("--device", default="cuda:0")
    p.add_argument("--check", action="store_true")
    args = p.parse_args()
    if not args.check:
        if args.trained is None or args.output.exists():
            p.error("Supply --trained and a new --output folder")
        generate(args.trained, args.study, args.output, args.device)
    check(args.output, args.study)
