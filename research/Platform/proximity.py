"""Measure goal proximity from original Gazebo pose samples and estimator ticks.

Use after study.py on the same local campaign. Measurements do not alter the
outcome or the 0.35 m threshold. By design no raw logs enter the portable table.
"""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from study import BANK, METHODS, ORDER, require, verify

FIELDS = ("acquisition", "layout", "controller", "outcome", "min_pose_gap_m", "pose_time_s",
          "min_estimated_gap_m", "estimate_time_s", "pose_gap_at_estimate_time_m",
          "estimate_ticks_in_goal", "guard_ticks", "decisions", "log_sha256")


def distance(sample, goal):
    point = sample[:2]
    if len(point) != 2 or not all(map(math.isfinite, point)):
        raise ValueError("Expected a finite horizontal position")
    return math.dist(point, goal)


def nearest(poses, ticks, goal):
    """Compare separate minima and also pair both gaps at one decision tick."""
    def measured(row):
        return distance([float(row[k]) for k in ("gz_x", "gz_y")], goal)
    closest = min(poses, key=measured)
    best = min(ticks, key=lambda r: distance(r["est"], goal))
    t = float(best["nav_s"])
    same = min(poses, key=lambda r: abs(float(r["nav_s"]) - t))
    require(abs(float(same["nav_s"]) - t) <= .0001, "Unmatched estimate time")
    require(abs(measured(same) - distance(best["xyz"], goal)) < 1e-5, "Unmatched pose")
    return (measured(closest), float(closest["nav_s"]), distance(best["est"], goal), t, measured(same),
            sum(distance(r["est"], goal) <= .35 for r in ticks), sum(r["guard"] for r in ticks), len(ticks))


def calculate(study, data):
    """Read the local run folders already accepted by the main audit."""
    verify(data, study)
    for r in data["gazebo"]["cases"]:
        batch = data["runs"]["current" if r["method"] == "PPO" else "frozen"]
        base = (study.parent / batch).resolve()
        capture = (base.parent / r["case_path"] / "capture").resolve()
        require(base.parent.parent == study.parent and capture.is_relative_to(base.parent)
                and capture.parent.name == r["layout"] + "+" + r["method"].split("-")[0],
                "Unexpected run path")
        with (capture/"trace.csv").open(newline="") as stream:
            poses = [v for v in csv.DictReader(stream) if v["phase"] == "nav"]
        ticks = [json.loads(line) for line in (capture/"decisions.jsonl").read_bytes().splitlines()]
        power = json.loads((capture/"power.json").read_bytes())
        ulog = (capture/power["ulog"]).resolve()
        require(ulog.parent == capture and ulog.suffix == ".ulg" and
                hashlib.sha256(ulog.read_bytes()).hexdigest() == r["log_sha256"], "Different ULog")
        require(len(ticks) == r["decision_count"] and abs(float(poses[-1]["nav_s"]) - r["nav_s"]) < .0001,
                "Different navigation segment")
        values = nearest(poses, ticks, BANK[r["layout"]]["goal"])
        require(values[6] == r["guard_steps"], "Guard count")
        yield (batch, r["layout"], r["method"], r["outcome"],
               *(format(v, ".6f") for v in values[:5]), *values[5:], r["log_sha256"])


def read_table(text, first, repeat=None):
    data = csv.DictReader(io.StringIO(text))
    require(tuple(data.fieldnames or []) == FIELDS, "Unexpected distance report columns")
    expected = {}
    for page in ([first, repeat] if repeat else [first]):
        for trial in page["gazebo"]["cases"]:
            run = page["runs"]["current" if trial["method"] == "PPO" else "frozen"]
            expected[run, trial["layout"], trial["method"]] = trial
    seen = set()
    for row in data:
        k = row["acquisition"], row["layout"], row["controller"]
        require(k not in seen and k in expected and k[1] in ORDER and k[2] in METHODS, "Unmatched distance row")
        seen.add(k)
        case = expected[k]
        require(case["outcome"] == row["outcome"] and case["log_sha256"] == row["log_sha256"]
                and case["decision_count"] == int(row["decisions"]) and case["guard_steps"] == int(row["guard_ticks"]),
                "Proximity record does not match flight")
        g, t, e, u, p = (float(row[x]) for x in FIELDS[4:9])
        count = int(row["estimate_ticks_in_goal"])
        require(all(math.isfinite(x) and x >= 0 for x in (g, t, e, u, p))
                and max(t, u) <= case["nav_s"] + .00001 and g <= min(p, case["goal_m"]) + .00001
                and abs(p-e) <= case["max_position_difference_m"] + .00001
                and 0 <= count <= case["decision_count"] and
                (e <= .350001 if count else e >= .349999), "Inconsistent proximity values")
        if row["outcome"] == "success":
            require(g <= .350001 and t <= 24.00001, "Unsubstantiated arrival")
    require(set(expected) == seen, "Missing proximity rows")
    return len(seen)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--first", type=Path, help="Audited comparison.json in the run folder")
    parser.add_argument("--repeat", type=Path, help="Optional second audited comparison.json")
    parser.add_argument("--output", type=Path, default=HERE/"Fixtures"/"proximity.csv")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    if not args.first:
        if args.repeat or not args.check:
            parser.error("Specify --first, or --check for the released records")
        from render import load
        page = load(HERE/"Fixtures"/"Review.html")
        n = read_table(args.output.read_text(encoding="ascii"), page, page.get("replication"))
        print("Verified proximity table against", n, "flight summaries. No raw logs read.")
        return
    stream = io.StringIO()
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(FIELDS)
    pages = []
    for path in [args.first] + ([args.repeat] if args.repeat else []):
        pages.append(json.loads(path.read_bytes()))
        writer.writerows(calculate(path.parent.resolve(), pages[-1]))
    text = stream.getvalue()
    n = read_table(text, *pages)
    if args.check:
        require(args.output.read_text(encoding="ascii") == text, "Proximity output changed")
    else:
        with args.output.open("x", encoding="ascii", newline="") as file:
            file.write(text)
    print("Compared pose and estimate gaps in", n, "original flight logs.")


if __name__ == "__main__":
    main()
