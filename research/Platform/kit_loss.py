"""Repeat a frozen sector-loss panel inside the Isaac Lab episode lifecycle.

The geometry and exposure schedule are shared with dropout_test.py. Each tick
injects only the sensor fields for both the policy and motion limiter. Preserve
the first terminal outcome in every slot. Use the same 200 layouts for APF.
"""
import argparse
from collections import Counter
import csv
import gzip
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from evaluate import METHODS, inspect_stage, sources
from dropout_test import EXPOSURES, RNG_SEED, inject, actors, HORIZON, DT, sha
from escape_protocol import stress_layout

FIX = HERE / "Fixtures"
OUTCOMES = ("success", "timeout", "collision")


def require(flag, message):
    if not flag:
        raise ValueError(message)


def bank():
    from uav_nav.benchmark.experiment import FAMILIES, make_layout
    return ([make_layout(94000+i, FAMILIES[i % len(FAMILIES)]) for i in range(100)]
            + [stress_layout(95000+i) for i in range(100)])


def load_csv(path):
    with path.open(encoding="ascii", newline="") as stream:
        return list(csv.DictReader(stream))


def provenance(study, panel):
    return dict(inputs=sha(panel/"loss.csv"), protocol=sha(HERE/"dropout_test.py"),
                code=sources(), evaluator=sha(Path(__file__)), rank_seed=RNG_SEED,
                actors={m:sha(p) for m,p in actors(study).items() if p}, methods=list(METHODS),
                dt=DT, steps=HORIZON, conditions=list(EXPOSURES))


def check(study, panel, target):
    meta = json.loads((target/"kit_loss.json").read_bytes())
    require(meta["setup"] == provenance(study, panel) and meta["csv"] == sha(target/"kit_loss.csv"),
            "Changed Kit panel or inputs")
    stage = meta["stage"]
    require(stage["prims_checked"] == 200 and stage["flags_checked"] == 7200 and
            stage["input_width"] == 76 and stage["max_sector_error_m"] < .001, "Stage validation")
    records = load_csv(target/"kit_loss.csv")
    reference = load_csv(panel/"loss.csv")
    expected = [(m,c,x["id"]) for m in METHODS for c in EXPOSURES for x in bank()]
    key = lambda r:(r["method"],r["condition"],r["layout"])
    require(len(records) == 4200 and [key(row) for row in records] == expected, "Kit matrix changed")
    require(len(reference) == 2800 and [key(r) for r in reference] == expected[1400:], "Reference matrix")
    for i, row in enumerate(records):
        steps = int(row["steps"])
        limit = 0 if row["condition"] == "original" else int(row["condition"][-1])
        require(row["outcome"] in OUTCOMES and 1 <= steps <= HORIZON
                and (row["outcome"] != "timeout" or steps == HORIZON)
                and 0 <= int(row["retreat_steps"]) <= steps - int(row["hold_steps"]) <= steps
                and 0 <= int(row["changed_flags"]) <= limit * steps
                and 0 <= float(row["path_m"]) <= steps * DT + .0001
                and math.isfinite(float(row["min_clearance_m"]))
                and 0 <= float(row["goal_m"]) <= 17.
                and (row["outcome"] != "success" or float(row["goal_m"]) <= .35001),
                "Invalid Kit outcome")
        if i >= 1400:
            base = reference[i-1400]
            require(all(row[k] == base[k] for k in ("outcome", "steps", "changed_flags", "hold_steps"))
                    and abs(float(row["min_clearance_m"])-float(base["min_clearance_m"])) <= .00002,
                    "Kit versus Torch discrepancy at "+str(key(row)))
    require(meta["counts"] == summarize(records), "Wrong Kit totals")
    print("Verified 4,200 Isaac Lab episode summaries, including 2,800 matched PPO rows.")


def summarize(records):
    return {m:{c:dict(Counter(r["outcome"] for r in records if r["method"]==m and r["condition"]==c))
               for c in EXPOSURES} for m in METHODS}


def validate_paths(rows, paths, layouts):
    """Check every pre-reset pose against the layout and terminal fields."""
    from cpu import segment_gap
    import platform_model as pm
    import numpy as np
    require(len(paths) == len(rows) == 4200 and len(layouts) == 200, "Path count")
    for i, (r, data) in enumerate(zip(rows, paths, strict=True)):
        l = layouts[i%200]
        a = np.asarray(data)
        require(l["id"] == r["layout"] and a.shape == (1+int(r["steps"]), 2) and np.isfinite(a).all()
                and math.dist(l["start"], a[0]) < 1e-5, "Bad Kit trajectory")
        segments = np.linalg.norm(np.diff(a, axis=0), axis=1)
        require(segments.max() <= .10001 and abs(segments.sum() - float(r["path_m"])) <= .001, "Path length")
        gap = 6 - pm.RADIUS - np.abs(a).max(axis=1)
        for x, y, radius in l["obstacles"]:
            gap = np.minimum(gap, np.linalg.norm(a-[x,y],axis=1) - radius - pm.RADIUS)
        goal = np.linalg.norm(a-l["goal"], axis=1)
        require(abs(gap.min()-float(r["min_clearance_m"])) < .0001 and
                abs(goal[-1]-float(r["goal_m"])) < .0001 and np.all(goal[:-1] > pm.NAV["goal_m"]), "Goal or clearance")
        contact = gap.min() <= .10001 and any(segment_gap(l,u,v) <= 0 for u,v in zip(a,a[1:]))
        require(bool(contact) == (r["outcome"] == "collision") and
                (not contact and goal[-1] <= pm.NAV["goal_m"]) == (r["outcome"] == "success"),
                "Terminal pose mismatch")


def run(study, panel, out):
    from uav_isaac import use_qingyun
    pm = use_qingyun()
    from isaaclab.app import launch_simulation  # noqa: F401
    import torch
    from escape_policy import EscapePolicy
    from escape_train import simulator
    from escape_eval import rollout
    from run import observations_valid
    torch.set_num_threads(1)
    layouts = bank()
    models = actors(study)
    device = "cuda:0"
    n = len(layouts)
    ranks = torch.rand((HORIZON, n, 36), generator=torch.Generator().manual_seed(RNG_SEED)).to(device)
    out.mkdir(exist_ok=False, parents=True)
    records, paths = [], []
    with simulator(layouts, 7, device) as env:
        stage = inspect_stage(env, layouts)
        capture = env._pre_physics_step

        def step(actions):
            capture(actions)
            env.trace_pose = env.position.clone()

        env._pre_physics_step = step
        for method, path in models.items():
            if path is None:
                act = env.geometry.apf_action
            else:
                policy = EscapePolicy(path, device)
                policy.reset(n)
                act = policy.act
            for mode in EXPOSURES:
                changes = []

                def decide(normal):
                    rank = ranks[0 if mode == "stuck3" else len(changes)]
                    scan = inject(normal, rank, mode)
                    require(bool(observations_valid(scan, n)), "Unusable perturbed scan")
                    changes.append((normal[:,40:] != scan[:,40:]).sum(dim=1))
                    # env.step reads exactly the scan presented to the actor.
                    # Sensing at the next pose and reset scans remain unmodified.
                    env._policy_obs = scan
                    env._min_range = scan[:, :36].amin(dim=1) * pm.NAV["policy_range_m"]
                    env._center_range = env._min_range
                    return act(scan)

                result = rollout(env, layouts, decide, method)
                edits = torch.stack(changes, dim=0).cumsum(dim=0).cpu().tolist()
                for i, r in enumerate(result):
                    steps = r["steps"]
                    label, = [k for k in OUTCOMES if r[k]]
                    records.append(dict(method=method, condition=mode, layout=r["layout_id"], steps=steps,
                                        outcome=label, hold_steps=r["guard_stop_steps"], retreat_steps=r["retreat_steps"],
                                        changed_flags=edits[steps-1][i], min_clearance_m=round(r["min_clearance_m"],5),
                                        goal_m=round(r["goal_distance_m"],5), path_m=round(r["path_length_m"],5)))
                    paths.append(r["path"])
                print(method, mode, Counter(r["outcome"] for r in records[-n:]), flush=True)
        with gzip.open(out/"paths.json.gz","wt", encoding="ascii") as f:
            json.dump(paths, f, allow_nan=False, separators=(",",":"))
        with (out/"kit_loss.csv").open("x", encoding="ascii", newline="") as dest:
            w = csv.DictWriter(dest, fieldnames=tuple(records[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(records)
        validate_paths(records, paths, layouts)
        meta = dict(setup=provenance(study, panel), stage=stage, device=torch.cuda.get_device_name(0),
                    counts=summarize(records), csv=sha(out/"kit_loss.csv"), paths=sha(out/"paths.json.gz"))
        (out/"kit_loss.json").write_text(json.dumps(meta, indent=2, allow_nan=False)+"\n", encoding="ascii", newline="\n")
        check(study, panel, out)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--study", type=Path, default=FIX)
    p.add_argument("--panel", type=Path, default=FIX)
    p.add_argument("--output", type=Path, default=FIX)
    p.add_argument("--check", action="store_true")
    p.add_argument("--paths", action="store_true")
    a = p.parse_args()
    if not a.check:
        if a.output.exists() or a.paths:
            p.error("Choose a fresh output directory. --paths requires --check.")
        run(a.study.resolve(), a.panel.resolve(), a.output.resolve())
    else:
        check(a.study, a.panel, a.output)
        if a.paths:
            archive = a.output/"paths.json.gz"
            require(sha(archive) == json.loads((a.output/"kit_loss.json").read_bytes())["paths"], "Different path file")
            with gzip.open(archive) as f:
                validate_paths(load_csv(a.output/"kit_loss.csv"), json.load(f), bank())
            print("Recomputed path and goal checks for 4,200 full local traces.")
