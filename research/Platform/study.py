"""Build a portable comparison from independent Isaac Lab and Gazebo evidence."""

import argparse
from collections import Counter
import gzip
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
STUDY = HERE.parent / "FlightStudy"
sys.path[:0] = [str(HERE), str(STUDY / "Tools")]

import audit
from cpu import segment_gap
from evaluate import METHODS, actors, sources
from escape_protocol import DT, HORIZON, counts, exit_plane, exited
import platform_model as pm
import numpy as np
from select_model import validate

read, sha, require = audit.read, audit.sha, audit.require
ORDER, BANK = audit.ORDER, audit.BANK
SPLITS = {"paired": 6, "standard": 60, "varied": 40}


def compact(obj):
    return json.dumps(obj, ensure_ascii=True, allow_nan=False, separators=(",", ":"))


def matrix():
    return {(key, m) for key in ORDER for m in METHODS}


def selection(study):
    winner = read(study / "winner.json")
    require(winner["platform_sha256"] == pm.SPEC_HASH and sha(study / "actor_v2.json") == winner["actor_sha256"],
            "Selection does not match the current profile")
    if (study / "seed7").is_dir():
        require(validate(study, True) == winner["scores"] and winner["seed"] == winner["scores"][0]["seed"],
                "Different seed selection")
        require(sha(study / f"seed{winner['seed']}/ppo.zip") == winner["model_sha256"], "Checkpoint changed")
        require(sha(STUDY / "Policy/train.py") == winner["trainer_adapter_sha256"]
                and sha(STUDY / "Protocol.json") == winner["protocol_sha256"], "Training protocol changed")
    else:
        require(winner == read(HERE / "Fixtures/winner.json"), "Unknown external actor")
    return winner


def check_isaac(folder, study, cpu):
    meta = read(folder / "manifest.json")
    require(meta["status"] == "completed" and meta["dt"] == DT and meta["horizon"] == HORIZON
            and meta["code"] == sources(), "Changed Isaac Lab inputs or clock")
    require(meta["stage"]["prims_checked"] == 106 and meta["stage"]["sectors"] == 3816
            and meta["stage"]["max_sector_error_m"] <= .001, "Initial exposure or stage audit")
    require(meta["actors"] == {k: sha(p) for k, p in actors(study).items() if p}, "Unmatched models")
    require(set(meta["files"]) == {"layouts.json", "episodes.json.gz"}, "Missing recordings")
    for name, digest in meta["files"].items():
        require(sha(folder / name) == digest, "Isaac data changed")
    banks = read(folder / "layouts.json")
    layouts = {r["id"]: r for group in banks.values() for r in group}
    require(len(layouts) == 106 and {k: len(g) for k, g in banks.items()} == SPLITS
            and {r["id"]: r for r in banks["paired"]} == BANK, "Layout bank")
    for name, start in (("standard", 90000), ("varied", 91000)):
        require([r["layout_seed"] for r in banks[name]] == list(range(start, start+SPLITS[name])), "Test seeds")
    with gzip.open(folder / "episodes.json.gz") as file:
        rows = json.load(file)
    require(len(rows) == 318 and {(r["layout_id"], r["controller"]) for r in rows}
            == {(key, method) for key in layouts for method in METHODS}, "Isaac coverage")
    require(cpu["platform_sha256"] == pm.SPEC_HASH and len(cpu["episodes"]) == 18
            and {(r["layout"], r["method"]) for r in cpu["episodes"]} == matrix(), "CPU coverage")
    reference = {(r["layout"], r["method"]): r for r in cpu["episodes"]}
    paired, short = [], []
    discrepancy = 0.
    for row in rows:
        key, method = row["layout_id"], row["controller"]
        layout, path = layouts[key], row["path"]
        require(layout in banks[row["split"]] and row["layout_seed"] == layout["layout_seed"]
                and row["family"] == layout["family"], "Wrong group")
        require(len(path) == row["steps"] + 1 and 1 <= row["steps"] <= HORIZON
                and math.dist(layout["start"], path[0]) < 1e-5
                and abs(audit.paths(path)-row["path_length_m"]) < .001, "Isaac path")
        pts = np.array(path)
        require(np.isfinite(pts).all() and np.linalg.norm(np.diff(pts, axis=0), axis=1).max() <= .10001,
                "Non-finite or discontinuous trajectory")
        gaps = 6 - pm.RADIUS - np.abs(pts).max(axis=1)
        for x, y, radius in layout["obstacles"]:
            gaps = np.minimum(gaps, np.linalg.norm(pts - [x, y], axis=1) - radius - pm.RADIUS)
        require(abs(float(gaps.min()) - row["min_clearance_m"]) < .0001, "Clearance")
        goals = np.linalg.norm(pts - layout["goal"], axis=1)
        # Kinematic collision uses the swept segment and the enclosing horizontal disc.
        crossing = False
        if gaps.min() <= .10001:
            crossing = any(segment_gap(layout, a, b) <= 0 for a, b in zip(pts, pts[1:]))
        require(crossing == row["collision"] and abs(goals[-1]-row["goal_distance_m"]) < .0001
                and np.all(goals[:-1] > pm.NAV["goal_m"])
                and row["success"] == (goals[-1] <= pm.NAV["goal_m"] and not crossing)
                and sum(row[k] for k in ("success", "collision", "timeout")) == 1
                and (not row["timeout"] or row["steps"] == HORIZON), "Isaac outcome")
        plane = exit_plane(layout)
        event = next((i for i, pt in enumerate(path) if exited(plane, pt)), None) if plane else None
        require(event == row["exit_step"], "Exit time")
        label = next(k for k in ("success", "collision", "timeout") if row[k])
        record = dict(layout=key, method=method, outcome=label, steps=row["steps"],
                      guard_steps=row["guard_stop_steps"], split=row["split"],
                      goal_m=round(row["goal_distance_m"], 5), path_m=round(row["path_length_m"], 5),
                      min_clearance_m=round(row["min_clearance_m"], 5))
        short.append(record)
        if row["split"] == "paired":
            ref = reference[key, method]
            require(label == ref["outcome"] and row["steps"] == ref["steps"] and
                    ref["guard_steps"] == row["guard_stop_steps"] and len(ref["path"]) == len(path),
                    "CPU outcome difference")
            discrepancy = max(discrepancy, float(np.max(np.linalg.norm(pts - ref["path"], axis=1))))
            paired.append(dict(**record, nav_s=round(row["steps"] * DT, 3),
                               trace=[[round(i*DT, 2), round(p[0], 5), round(p[1], 5),
                                       pm.NAV["height_agl_m"]] for i, p in enumerate(path)]))
    require(discrepancy <= .001, "CPU / Isaac trajectory disagreement exceeds 1 mm")
    for m in METHODS:
        for key in SPLITS:
            require(counts([r for r in rows if r["controller"] == m and r["split"] == key])
                    == meta["split_counts"][m][key], "Split totals")
    return dict(paired=paired, cases=short, counts=meta["split_counts"], stage=meta["stage"],
                raw_sha256=meta["files"], cpu_max_error_m=discrepancy, cuda_device=meta["device"])


def flight(folder, study, method):
    record = audit.inspect(folder, study)
    require(record["profile"] == "qingyun2" and record["rtf_cap"] == .4, "Incorrect flight profile")
    require(record["method"] == ("PPO" if method == "PPO-frozen" else method), "Method")
    trace = [r for r in record.pop("trace") if r[-1] == "nav"]
    # Retain 10 Hz samples and the last observation. Score contacts and
    # distances on all raw samples before reducing the display trace.
    display = []
    next_time = 0.
    for i, point in enumerate(trace):
        if point[0] < next_time and i+1 < len(trace):
            continue
        display.append(point[:4])
        next_time += DT
    require(display[-1][0] == round(record["nav_s"], 4), "Terminal clock")
    decisions = list(map(json.loads, (folder / "capture/decisions.jsonl").read_bytes().splitlines()))
    scans = []
    for i, d in enumerate(decisions):
        if i % 3 == 0 or i+1 == len(decisions):
            # Sparse display only. Zero is a near alarm, -1 means no valid return.
            bins = [-1 if j in d["lidar"]["missing"] else round(600 * v) for j, v in enumerate(d["obs"][:36])]
            scans.append([round(d["nav_s"], 4), *bins])
    print(method, record["layout"], record["outcome"], record["nav_s"], "s",
          record["decision_count"], "decisions", flush=True)
    record["method"] = method
    record["trace"], record["scans_cm"] = display, scans
    record["log_sha256"] = next(v for k, v in record.pop("files").items() if k.endswith(".ulg"))
    return record

def collect(base, batch):
    results = []
    expected = read(batch / "jobs.json")
    for job in expected:
        folder = batch / job
        if not read(folder / "status.json")["accepted"]:
            from review_batch import aborted_start, failed_attach
            if aborted_start(folder) or failed_attach(folder):
                candidates = [d / job for d in sorted(base.glob("startup-*")) if (d / job / "status.json").exists()]
                require(len(candidates) == 1, "Expected one bounded startup retry")
                folder = candidates[0]
        require(read(folder / "status.json")["name"] == job, "Wrong job")
        results.append(folder)
    return results


def summarize(flights):
    out = {}
    for method in METHODS:
        group = [f for f in flights if f["method"] == method]
        ticks = sum(v["decision_count"] for v in group)
        out[method] = dict(n=len(group), **{key: sum(v["outcome"] == key for v in group)
                                          for key in ("success", "timeout", "collision")},
                           integration=sum(v["integration_pass"] for v in group),
                           decisions=ticks, missing_sectors=sum(v["missing_sectors"] for v in group),
                           voltage_min_v=min(v["voltage"][0] for v in group),
                           voltage_max_v=max(v["voltage"][1] for v in group),
                           max_age_s=max(v["max_cloud_age_s"] for v in group),
                           sampled_clouds=sum(v["cloud_samples"] for v in group),
                           max_sector_error_m=max(v["max_sensor_error_m"] for v in group),
                           moving_references=sum(v["px4_moving_refs"] for v in group))
    return out


def build(args):
    study = args.study.resolve()
    winner = selection(study)
    isaac = check_isaac(args.isaac, study, read(args.cpu))
    print("Checked 318 Isaac episodes and 18 independent CPU paths", flush=True)
    if args.isaac_only:
        print("Maximum position discrepancy (m)", isaac["cpu_max_error_m"])
        return
    require(args.frozen is not None and args.current is not None, "Expected two Gazebo sets")
    frozen = args.frozen.resolve().parent
    require(read(frozen / "winner.json") == read(STUDY / "Fixtures/winner.json")
            and sha(frozen / "actor_v2.json") == read(frozen / "winner.json")["actor_sha256"],
            "Incorrect prior actor")
    current = args.current.resolve().parent
    require(read(current / "winner.json") == winner and sha(current / "actor_v2.json") == winner["actor_sha256"],
            "Unmatched current actor")
    flights = []
    for base, batch, adapted in ((frozen, args.frozen.resolve(), False), (current, args.current.resolve(), True)):
        for folder in collect(base, batch):
            label = folder.name.split("+")[1]
            if label == "PPO" and not adapted:
                label = "PPO-frozen"
            flights.append(flight(folder, base, label))
    require(len(flights) == 18 and {(r["layout"], r["method"]) for r in flights} == matrix(), "Gazebo coverage")
    for k in ("firmware", "pace", "observer", "lidar_binary_sha256", "platform_sha256", "stack"):
        require(all(v[k] == flights[0][k] for v in flights) and flights[0][k], "Mixed flight stack: "+k)
    out = dict(schema="qingyun-review/1", platform_sha256=pm.SPEC_HASH, frames="ENU metres, navigation seconds",
               runs=dict(isaac=args.isaac.parent.name+"/"+args.isaac.name,
                         frozen=frozen.name+"/"+args.frozen.name, current=current.name+"/"+args.current.name),
               selection=winner, layouts=[BANK[k] for k in ORDER], isaac=isaac,
               gazebo=dict(cases=flights, counts=summarize(flights)))
    verify(out, study)
    if args.output:
        if args.check:
            require(read(args.output) == out, "Changed comparison")
        else:
            with args.output.open("x", encoding="ascii", newline="\n") as file:
                file.write(compact(out)+"\n")
    print("Verified counts", out["gazebo"]["counts"])


def verify(obj, study=HERE / "Fixtures"):
    """Check the portable record without reading or claiming to check private flight logs."""
    require(obj["schema"] == "qingyun-review/1" and obj["platform_sha256"] == pm.SPEC_HASH
            and obj["selection"] == selection(study) and obj["layouts"] == [BANK[k] for k in ORDER], "Review identity")
    isaac, gazebo = obj["isaac"], obj["gazebo"]
    require(len(isaac["cases"]) == 318 and len({(r["layout"], r["method"]) for r in isaac["cases"]}) == 318,
            "Isaac coverage")
    for m in METHODS:
        for key, size in SPLITS.items():
            items = [r for r in isaac["cases"] if r["method"] == m and r["split"] == key]
            totals = Counter(r["outcome"] for r in items)
            expected = isaac["counts"][m][key]
            require(len(items) == size == expected["n"] and all(totals[k] == expected[k]
                    for k in ("success", "timeout", "collision")), "Isaac labels")
            require(all(r["steps"] in range(1, HORIZON+1) and (r["outcome"] != "timeout" or r["steps"] == HORIZON)
                        and (r["outcome"] != "success" or r["goal_m"] <= pm.NAV["goal_m"]+.00001)
                        for r in items), "Invalid Isaac summary")
    for name, rows in (("Isaac", isaac["paired"]), ("Gazebo", gazebo["cases"])):
        require(len(rows) == 18 and {(r["layout"], r["method"]) for r in rows} == matrix(), name+" paired coverage")
        for row in rows:
            pts = np.array(row["trace"])
            require(pts.ndim == 2 and pts.shape[1] == 4 and len(pts) >= 10 and np.isfinite(pts).all()
                    and (np.diff(pts[:, 0]) >= 0).all() and abs(pts[-1, 0] - row["nav_s"]) < .0001
                    and abs(math.dist(pts[-1, 1:3], BANK[row["layout"]]["goal"]) - row["goal_m"]) < .00003,
                    "Invalid trajectory")
            if row["outcome"] == "success":
                require(row["goal_m"] <= .35001 and row["nav_s"] <= 24.00001, "Invalid arrival")
            elif row["outcome"] == "timeout":
                require(24. <= row["nav_s"] <= 24.3, "Short timeout")
            else:
                require(row["outcome"] == "collision", "Unknown outcome")
            if name == "Isaac":
                item = next(r for r in isaac["cases"] if r["layout"] == row["layout"] and r["method"] == row["method"])
                require(all(row[k] == v for k, v in item.items()) and len(pts) == row["steps"]+1, "Pair mismatch")
            else:
                require(row["platform_sha256"] == pm.SPEC_HASH and row["profile"] == "qingyun2"
                        and row["px4_moving_refs"] >= 8 and row["max_cloud_age_s"] <= .15
                        and row["max_sensor_error_m"] <= 1e-5 and row["max_replay_error"] <= 2e-5
                        and row["cloud_samples"] == math.ceil(row["decision_count"]/40)
                        and row["acknowledgements"] == 3 and row["max_gap_s"] <= 1.5
                        and row["voltage"][0] > 0 and row["power_count"] > 10, "Gazebo evidence")
                require(len(row["scans_cm"]) >= 2 and all(len(s) == 37 and all(type(x) is int and -1 <= x <= 600
                        for x in s[1:]) for s in row["scans_cm"]), "Malformed sector encoding")
    require(gazebo["counts"] == summarize(gazebo["cases"]), "Gazebo totals")
    return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=HERE / "Fixtures")
    parser.add_argument("--isaac", type=Path, required=True)
    parser.add_argument("--cpu", type=Path, required=True)
    parser.add_argument("--isaac-only", action="store_true")
    parser.add_argument("--frozen", type=Path)
    parser.add_argument("--current", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--check", action="store_true")
    build(parser.parse_args())
