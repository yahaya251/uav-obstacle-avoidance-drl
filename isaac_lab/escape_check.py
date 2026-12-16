#!/usr/bin/env python3
"""Independent, read-only scalar audit of the Isaac Lab escape study.

No Kit, torch, training code, pickle loading or network operations. The auditor
verifies the SB3 data header, recorded hashes and trajectory-derived metrics.
It cannot infer that a network produced a trajectory from positions alone.
"""
import argparse
from collections import Counter, defaultdict
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import fmean
import sys
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
SEEDS = (7, 17, 27)
METHODS = ("APF", "Direct", "PPO-original", "PPO-cold-7") + tuple(
    f"{kind}-{seed}" for seed in SEEDS for kind in ("BC", "PPO"))
SPLITS = {"reference": 30000, "fresh": 50000, "stress": 70000}
FAMILIES = ("open", "single_obstacle", "staggered", "corridor", "u_trap")
U_FAMILIES = ("u_trap", "u_stress")
OUTCOMES = ("success", "collision", "timeout")
DT, HORIZON = .1, 240
GOAL, RADIUS, STOP, WALL = .35, .20, .55, 6.
ANGLE = math.tau / 720
# Positions are serialized from CUDA float32 tensors. All audit math is scalar float64.
EPS, DIST_EPS = 5e-6, 1e-4


def require(ok, message):
    if not ok:
        raise ValueError(message)


def strict_json(data):
    def stop(s):
        raise ValueError("Non-finite JSON token: " + s)
    def unique(items):
        d = dict(items)
        require(len(items) == len(d), "Repeated JSON field")
        return d
    return json.loads(data, object_pairs_hook=unique, parse_constant=stop)


def read(path):
    return strict_json(path.read_bytes())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def source_map():
    files = [HERE / f for f in ("escape_eval.py", "escape_protocol.py", "escape_train.py", "escape_policy.py")]
    files += [HERE / "uav_isaac" / f for f in ("env.py", "geometry.py", "env_cfg.py")]
    files.append(HERE.parent / "src/uav_nav/benchmark/experiment.py")
    return {p.name: digest(p) for p in files}


def check_files(root, expected, mandatory):
    require(set(expected) >= set(mandatory), f"Missing declared hashes in {root.name}")
    for name, value in expected.items():
        path = (root / name).resolve()
        require(path.parent == root.resolve() and digest(path) == value, f"Changed file {name}")


def header(path):
    # SB3 stores parameters as zip members. Only read plain JSON, never unpickle them.
    with ZipFile(path) as archive:
        require(archive.testzip() is None and "policy.pth" in archive.namelist(), "Invalid saved network")
        return strict_json(archive.read("data"))


def validate_scores(entry, rows):
    data = entry["episodes"]
    require(set(data) == {x["id"] for x in rows}, "Unexpected validation IDs")
    for v in data.values():
        require(v["outcome"] in OUTCOMES and 1 <= v["steps"] <= HORIZON and
                (v["outcome"] != "timeout" or v["steps"] == HORIZON), "Invalid validation record")
    goals = {key for key, row in data.items() if row["outcome"] == "success"}
    require(entry["success"] == len(goals) and entry["u_success"] ==
            sum(row["family"] in U_FAMILIES and row["id"] in goals for row in rows),
            "Incorrect validation summary")


def verify_training(directory, seed, control, sources):
    meta = read(directory / "training.json")
    require(meta["status"] == "completed" and meta["seed"] == seed and meta["control"] is control
            and meta["source"] == sources["escape_train.py"] and meta["protocol"] == sources["escape_protocol.py"],
            f"Training source or configuration mismatch in {directory.name}")
    initial = "init.zip" if control else "bc.zip"
    check_files(directory, meta["files"], ["examples.json", initial, "ppo.zip",
                                           "train-layouts.json", "validation-layouts.json"])
    before, after = header(directory / initial), header(directory / "ppo.zip")
    for key, mkey in (("seed", "seed"), ("learning_rate", "learning_rate"), ("n_envs", "n_envs"),
                      ("n_steps", "rollout_steps"), ("n_epochs", "n_epochs"), ("batch_size", "batch_size")):
        require(before[key] == after[key] == meta[mkey], f"SB3 {key} disagrees with {directory.name}")
    require(before["num_timesteps"] == 0 and meta["rl_steps"] == after["num_timesteps"] == 303104,
            "PPO budget mismatch")
    require([item["step"] for item in meta["ppo_curve"]] == list(range(8192, 303105, 8192)) and
            meta["n_envs"] == 64 and meta["rollout_steps"] == 128, "Unmatched PPO rollout clock")
    require(len(meta["anchors"]) == (0 if control else 37)
            and (bool(meta["bc_loss"]) is not control), "Missing warm start or extra control updates")
    require(meta["anchor_updates_per_rollout"] == (0 if control else 16)
            and meta["supervised_steps_used"] == (0 if control else meta["examples"] + sum(meta["aggregation"]))
            and meta["anchor_rows"] == (0 if control else meta["examples"] + meta["aggregation"][-1]),
            "Inconsistent actor-supervision accounting")
    train, val = [read(directory / f"{k}-layouts.json") for k in ("train", "validation")]
    labels = read(directory / "examples.json")
    require(set(labels) == {r["id"] for r in train} and sum(labels.values()) == meta["examples"] and
            sum(n > 0 for n in labels.values()) == meta["teacher_routes"], "Demonstration count mismatch")
    for key in ("episodes_bc", "episodes_ppo"):
        validate_scores(meta[key], val[:20])
    for key in ("variation_initial", "variation_ppo"):
        validate_scores(meta[key], val[20:])
    return train, val


def point(xy):
    return (isinstance(xy, (tuple, list)) and len(xy) == 2 and
            all(type(x) in (int, float) and math.isfinite(x) and abs(x) <= WALL for x in xy))


def check_layouts(groups, training, validation):
    require(set(groups) == set(SPLITS), "Wrong evaluation splits")
    expected = {"train": list(range(200)) + list(range(20000, 20100)),
                "validation": list(range(10000, 10020)) + list(range(12000, 12040))}
    expected.update({name: list(range(start, start+60)) for name, start in SPLITS.items()})
    geometries, ids, seeds = set(), set(), set()
    test = {}
    for split, batch in {"train": training, "validation": validation, **groups}.items():
        require([layout["layout_seed"] for layout in batch] == expected[split], f"Wrong seeds in {split}")
        for layout in batch:
            seed = layout["layout_seed"]
            family = ("u_stress" if 12000 <= seed < 12040 or 20000 <= seed < 20100
                      or split == "stress" else FAMILIES[seed % 5])
            key = layout["id"]
            require(family == layout["family"] and key == f"{family}-{seed}", f"Layout mismatch {key}")
            require(point(layout["start"]) and point(layout["goal"]), f"Invalid endpoints for {key}")
            for x, y, r in layout["obstacles"]:
                require(point((x, y)) and 0 < r < WALL, f"Invalid cylinder in {key}")
            shape = json.dumps([layout[k] for k in ("start", "goal", "obstacles")])
            require(key not in ids and seed not in seeds and shape not in geometries,
                    f"Reused ID, seed or geometry at {key}")
            geometries.add(shape)
            ids.add(key)
            seeds.add(seed)
            if split in SPLITS:
                test[key] = (split, layout)
    return test


def clearance_and_stop(point_xy, obstacles):
    """Closest sector minimum from the nearest ray to each cylinder axis.

    Pooling 720 rays does not change the global minimum. Ray-circle range
    increases with the angular error, so only the closest bearing can win.
    The four axis-aligned wall normals are present in the ray grid.
    """
    x, y = point_xy
    clearance = nearest = WALL - max(abs(x), abs(y))
    for cx, cy, radius in obstacles:
        dx, dy = cx-x, cy-y
        distance = math.hypot(dx, dy)
        gap = distance - radius
        clearance = min(clearance, gap)
        if gap > STOP + EPS:
            continue
        error = math.remainder(math.atan2(dy, dx), ANGLE)
        transverse = distance * math.sin(error)
        if abs(transverse) > radius:
            continue
        ray = distance * math.cos(error) - math.sqrt(max(0., radius*radius - transverse*transverse))
        nearest = min(nearest, ray)
    return clearance - RADIUS, nearest <= STOP, abs(nearest - STOP) <= EPS


def hit(old, new, obstacles):
    if max(map(abs, new)) >= WALL - RADIUS:
        return True
    dx, dy = new[0] - old[0], new[1] - old[1]
    d2 = dx*dx + dy*dy
    for x, y, r in obstacles:
        ux, uy = x-old[0], y-old[1]
        q = min(1., max(0., (ux*dx+uy*dy)/d2)) if d2 else 0.
        if math.hypot(ux-q*dx, uy-q*dy) <= r + RADIUS:
            return True
    return False


def first_exit(layout, path):
    if layout["family"] not in U_FAMILIES:
        return None
    a, b = layout["obstacles"][-2:]
    angle = math.radians(layout.get("stress", {}).get("heading_deg", 0.0))
    c, s = math.cos(angle), math.sin(angle)
    projections = [c * p[0] + s * p[1] for p in (a, b)]
    require(abs(projections[0] - projections[1]) < EPS, "Inconsistent U tips")
    boundary = fmean(projections) - .5
    return next((i for i, (x, y) in enumerate(path) if c*x+s*y <= boundary), None)


def verify_trace(row, path, layout):
    n = row["steps"]
    require(type(n) is int and 1 <= n <= HORIZON and len(path) == n+1 and all(map(point, path)),
            "Invalid path length, steps or coordinate")
    require(math.dist(path[0], layout["start"]) <= EPS, "Wrong starting position")
    require(all(type(row[k]) is bool for k in OUTCOMES) and sum(row[k] for k in OUTCOMES) == 1 and
            math.isfinite(row["episode_return"]), "Contradictory episode flags")
    require(type(row["guard_stop_steps"]) is int and 0 <= row["guard_stop_steps"] <= n,
            "Invalid guard count")
    require(first_exit(layout, path) == row["exit_step"], "Wrong first exit step")
    prev_delta = (0., 0.)
    guards = ambiguous = 0
    clearance, near, borderline = clearance_and_stop(path[0], layout["obstacles"])
    minimum, length = clearance, 0.
    for t, (a, b) in enumerate(zip(path, path[1:]), 1):
        delta = (b[0]-a[0], b[1]-a[1])
        move = math.hypot(*delta)
        length += move
        require(move <= DT + EPS, "Displacement exceeds maximum speed")
        if borderline:
            ambiguous += 1
        if near:
            guards += 1
            require(move <= EPS, "Moving after the range stop")
        else:
            require(math.dist(prev_delta, delta) <= DT*DT + EPS, "Acceleration exceeds limit")
        prev_delta = delta
        # At most 0.10 m per step. A segment cannot hit a sphere farther
        # from its start than its own length, so far-away rows avoid projection.
        collision = clearance <= move + EPS and hit(a, b, layout["obstacles"])
        distance = math.dist(b, layout["goal"])
        success = not collision and distance <= GOAL
        if t < n:
            require(not collision and not success, "A terminal state was passed before the reported end")
        clearance, near, borderline = clearance_and_stop(b, layout["obstacles"])
        minimum = min(minimum, clearance)
    require(row["guard_stop_steps"] == guards, "Range-stop count disagrees with stored trajectory")
    require(collision == row["collision"] and success == row["success"] and
            row["timeout"] == (n == HORIZON and not success and not collision), "Invalid terminal outcome")
    require(abs(row["path_length_m"] - length) <= DIST_EPS and
            abs(row["min_clearance_m"] - minimum) <= EPS and
            abs(row["goal_distance_m"] - distance) <= EPS, "Path, clearance or goal distance mismatch")
    return ambiguous


def aggregate(rows):
    sample = [r for r in rows if r["family"] in U_FAMILIES]
    flags = Counter(k for r in rows for k in OUTCOMES if r[k])
    return {"n": len(rows), **{k: flags[k] for k in OUTCOMES}, "u_n": len(sample),
            "u_exit": sum(r["exit_step"] is not None for r in sample),
            "u_success": sum(r["success"] for r in sample),
            "guard_episodes": sum(r["guard_stop_steps"] > 0 for r in rows)}


def paired(before, after):
    require(before.keys() == after.keys(), "Pairing keys differ")
    shared = [k for k in before if before[k]["success"] and after[k]["success"]]
    return {
        "paired": len(before), "common_success": len(shared),
        "gained_goals": sum(after[k]["success"] and not before[k]["success"] for k in before),
        "lost_goals": sum(before[k]["success"] and not after[k]["success"] for k in before),
        "common_mean_after_minus_before_m": (
            fmean(after[k]["path_length_m"] - before[k]["path_length_m"] for k in shared) if shared else None),
    }


def check_rows(rows, paths, test, summary):
    expected = {(controller, key) for controller in METHODS for key in test}
    by_id, groups = {}, defaultdict(dict)
    for row in rows:
        key = (row["controller"], row["layout_id"])
        require(key in expected and key not in by_id, f"Unexpected or repeated row {key}")
        split, layout = test[key[1]]
        require(row["split"] == split and row["family"] == layout["family"] and
                row["layout_seed"] == layout["layout_seed"], f"Wrong split or geometry key {key}")
        by_id[key] = row
        groups[key[0], split][key[1]] = row
    require(by_id.keys() == expected, "Incomplete controller-by-layout matrix")
    seen, ambiguous = set(), 0
    for record in paths:
        key = (record["method"], record["id"])
        require(key in expected and key not in seen, f"Unexpected or repeated trajectory {key}")
        seen.add(key)
        try:
            ambiguous += verify_trace(by_id[key], record["xy"], test[key[1]][1])
        except ValueError as exc:
            raise ValueError(f"{key}: {exc}") from exc
    require(seen == expected, "Missing trajectories")
    tables = {name: {sp: aggregate(list(groups[name, sp].values())) for sp in SPLITS} for name in METHODS}
    require(tables == summary, "Published summary differs from reconstructed groups")
    for summaries in tables.values():
        for split, group in summaries.items():
            require(group["n"] == 60 and group["u_n"] == (60 if split == "stress" else 12),
                    "Incorrect denominator")
    deltas = {}
    for seed in SEEDS:
        after = f"PPO-{seed}"
        for before in ("APF", "PPO-original", "PPO-cold-7", f"BC-{seed}"):
            deltas[f"{after} vs {before}"] = {sp: paired(groups[before, sp], groups[after, sp]) for sp in SPLITS}
    return {"verified_trajectories": len(seen), "verified_steps": sum(r["steps"] for r in rows),
            "verified_terminal_states": len(by_id), "guard_threshold_nearby_samples": ambiguous,
            "reconstructed_groups": tables, "paired_differences": deltas}


def audit(output, training, original):
    manifest = read(output / "manifest.json")
    sources = source_map()
    require(manifest["status"] == "completed" and manifest["sources"] == sources,
            "Incomplete evaluation or source mismatch")
    check_files(output, manifest["outputs"], ("episodes.json", "summary.json", "layouts.json", "paths.jsonl.gz"))
    groups = read(output / "layouts.json")
    expected = {"PPO-original": digest(original)}
    require(original.resolve().parents[2].name == manifest["original_run"], "Wrong reference run")
    original_dir = original.resolve().parents[1] / "test"
    require(expected["PPO-original"] == read(original_dir / "manifest.json")["checkpoint_sha256"] and
            groups["reference"] == read(original_dir / "layouts.json"), "Original run reference mismatch")
    first = None
    for name, seed, control in [("control7", 7, True)] + [(f"seed{s}", s, False) for s in SEEDS]:
        root = training / name
        sets = verify_training(root, seed, control, sources)
        if first is None:
            first = sets
        require(sets == first, f"Training or validation layouts changed at {name}")
        if control:
            expected["PPO-cold-7"] = digest(root / "ppo.zip")
        else:
            expected[f"PPO-{seed}"] = digest(root / "ppo.zip")
            expected[f"BC-{seed}"] = digest(root / "bc.zip")
    require(expected == manifest["checkpoint_sha256"], "Evaluation archive digest mismatch")
    test = check_layouts(groups, *first)
    with gzip.open(output / "paths.jsonl.gz", "rt", encoding="ascii") as f:
        result = check_rows(read(output / "episodes.json"), (strict_json(line) for line in f),
                            test, read(output / "summary.json"))
    return {"passed": True, "scope": "Offline scalar reconstruction from stored trajectories",
            "manifest_sha256": digest(output / "manifest.json"), "verified_sources": len(sources),
            "verified_checkpoints": len(expected), "verified_training_runs": 4,
            "training_layouts": len(first[0]), "validation_layouts": len(first[1]),
            "evaluation_layouts": len(test), **result}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--training", type=Path, required=True)
    parser.add_argument("--original", type=Path, required=True)
    options = parser.parse_args()
    print(json.dumps(audit(options.output, options.training, options.original), indent=2, allow_nan=False))
