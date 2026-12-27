"""Policy and limiter diagnostics in the Torch geometry kernel, without Kit or PX4."""

import argparse
from collections import Counter
import csv
import gzip
import io
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))

from evaluate import HERE, actors, banks
from escape_protocol import DT, HORIZON, layouts, sha, stress_layout

# Order is fixed before opening any new test results. The last run changes
# only the mask passed to the actor. The guard always sees the true support.
CELLS = {
    "prior_hold": ("PPO-frozen", False, False),
    "prior_retreat": ("PPO-frozen", True, False),
    "current_hold": ("PPO", False, False),
    "current_retreat": ("PPO", True, False),
    "current_all_valid": ("PPO", True, True),
}


def layout_banks():
    from uav_nav.benchmark.experiment import FAMILIES, make_layout

    groups = banks()
    groups.update(new_standard=[make_layout(92000+i, FAMILIES[i % len(FAMILIES)]) for i in range(100)],
                  new_varied=[stress_layout(93000+i) for i in range(100)])
    ids, shapes = set(), set()
    for group in [layouts(k) for k in ("train", "augmented", "validation", "variation")] + list(groups.values()):
        for row in group:
            key = json.dumps([row[k] for k in ("start", "goal", "obstacles")])
            if key in shapes or row["layout_seed"] in ids:
                raise ValueError("Layout pools must be disjoint")
            shapes.add(key)
            ids.add(row["layout_seed"])
    return groups


def run_cell(bank, device, path, cell):
    import torch
    from escape_policy import EscapePolicy
    from uav_isaac import PLATFORM
    from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch

    method, recovery, force = CELLS[cell]
    policy = EscapePolicy(path, device)
    policy.reset(len(bank))
    geo = PlanarGeometry(bank, device=device)
    pos = geo.start.clone()
    vel = torch.zeros_like(pos)
    alive = torch.ones(len(bank), dtype=torch.bool, device=device)
    steps = torch.zeros_like(alive, dtype=torch.int32)
    held, outward, sensitive = (steps.clone() for _ in range(3))
    codes = steps.clone()
    path_length = torch.zeros_like(pos[:, 0])
    max_change = torch.zeros_like(path_length)
    total_change = torch.zeros_like(path_length)
    clearance = geo.clearance(pos)
    for step in range(HORIZON):
        obs, minimum = geo.observe(pos, vel)
        if cell == "current_retreat" or force:
            fake = obs.clone()
            fake[:, 40:] = 1.
        action = policy.act(fake if force else obs)
        if cell == "current_retreat":
            # Same trajectory, same first 40 values. No feedback of the probe.
            diff = (action-policy.act(fake)).norm(dim=1)
            max_change = torch.maximum(max_change, diff*alive)
            total_change += diff*alive
            sensitive += alive & (diff > 1e-5)
        v, stop = limit_velocity_batch(action, vel, minimum, DT,
                                       obs if recovery else None, geo.sector_directions)
        nxt = pos + DT*v*alive[:, None]
        steps += alive
        held += alive & stop
        outward += alive & ~stop & (minimum <= PLATFORM.STOP)
        path_length += (pos-nxt).norm(dim=1)
        clearance = torch.minimum(clearance, geo.clearance(nxt))
        contact = geo.collision(pos, nxt)
        arrived = (geo.goal-nxt).norm(dim=1) <= CONFIG.goal_radius
        codes += torch.where(alive, torch.where(contact, 2, arrived.int()), 0)
        alive &= ~contact & ~arrived
        pos, vel = nxt, v
        if not alive.any():
            break
    distance = (pos-geo.goal).norm(dim=1)
    outputs = torch.stack((codes, steps, held, outward, path_length, distance, clearance,
                           sensitive, max_change, total_change), dim=1).cpu().tolist()
    for layout, (code, n, h, r, length, gap, low, change, high, total) in zip(bank, outputs, strict=True):
        probe = cell == "current_retreat"
        yield dict(cell=cell, layout=layout["id"], seed=layout["layout_seed"], family=layout["family"],
                   outcome=("timeout","success","collision")[int(code)], steps=int(n),
                   hold_steps=int(h), retreat_steps=int(r), path_m=round(length, 5),
                   final_goal_m=round(gap, 5), min_clearance_m=round(low, 5),
                   changed_actions=int(change) if probe else "",
                   max_change_m_s=round(high, 7) if probe else "",
                   sum_change_m_s=round(total, 7) if probe else "")


def check_against_kit(rows, folder):
    with gzip.open(folder / "episodes.json.gz") as f:
        episodes = json.load(f)
    seen = {(r["layout_id"], r["controller"]):r for r in episodes}
    count = 0
    for r in rows:
        if r["cell"] not in ("current_retreat","prior_retreat") or r["split"].startswith("new_"):
            continue
        old = seen[r["layout"], CELLS[r["cell"]][0]]
        if (not old[r["outcome"]] or r["steps"] != old["steps"]
                or r["hold_steps"] != old["guard_stop_steps"] or r["retreat_steps"] != old["retreat_steps"]
                or abs(r["path_m"]-old["path_length_m"]) > .0001):
            raise ValueError(f"Kernel and Kit disagree for {r['cell']} {r['layout']}")
        count += 1
    if count != 212:
        raise ValueError("Incomplete kernel check")
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=HERE/"Fixtures")
    parser.add_argument("--isaac", type=Path, help="Optional newly recorded Kit result to compare")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", default="cuda:0")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Use a fresh output directory")
    from uav_isaac import use_qingyun
    pm = use_qingyun()
    import torch

    torch.set_num_threads(1)
    policies = actors(args.study.resolve())
    groups = layout_banks()
    rows, summary = [], {}
    for which, batch in (("regression", ["paired","standard","varied"]),
                         ("new", ["new_standard","new_varied"])):
        group = {r["id"]:k for k in batch for r in groups[k]}
        bank = [r for k in batch for r in groups[k]]
        for cell, (name, _, _) in CELLS.items():
            current = []
            for row in run_cell(bank, args.device, policies[name], cell):
                current.append(dict(split=group[row["layout"]], **row))
            print(which, cell, dict(Counter(r["outcome"] for r in current)), flush=True)
            rows.extend(current)
    for key in groups:
        summary[key] = {}
        for cell in CELLS:
            cases = [r for r in rows if r["split"] == key and r["cell"] == cell]
            counts = Counter(r["outcome"] for r in cases)
            data = dict(n=len(cases), **{k:counts[k] for k in ("success","timeout","collision")},
                        steps=sum(r["steps"] for r in cases), hold_steps=sum(r["hold_steps"] for r in cases),
                        retreat_steps=sum(r["retreat_steps"] for r in cases))
            if cell == "current_retreat":
                data["changed_actions"] = sum(r["changed_actions"] for r in cases)
                data["mean_change_m_s"] = sum(r["sum_change_m_s"] for r in cases) / data["steps"]
            summary[key][cell] = data
    out = io.StringIO()
    writer = csv.DictWriter(out, fieldnames=tuple(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    args.output.mkdir(parents=True, exist_ok=False)
    csv_file = args.output / "diagnostics.csv"
    csv_file.write_text(out.getvalue(), encoding="ascii", newline="\n")
    result = dict(schema="coverage-mechanisms/1", scope="Torch geometry diagnostics only",
                  rows=len(rows), platform_sha256=pm.SPEC_HASH, script=sha(Path(__file__)),
                  actors={k:sha(v) for k,v in policies.items() if v},
                  dt=DT, horizon=HORIZON, device=args.device, counts=summary, sha256=sha(csv_file))
    if args.isaac:
        result["kit_matched"] = check_against_kit(rows, args.isaac)
    (args.output / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n",
                                              encoding="ascii", newline="\n")
    print("Wrote", len(rows), "diagnostic rows to", args.output)


if __name__ == "__main__":
    main()
