"""Re-evaluate only recorded decisions. The simulator and controller state never receive the probe."""
import argparse
import copy
import csv
import io
import json
import math
from pathlib import Path
import statistics
import sys
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from cpu import sensor_link as link
import render
from study import STUDY, require, sha
from starts import sources

FIX = HERE/"Fixtures"
EPS = 1e-5
HEAD = ("run", "layout", "method", "ulog_sha256", "decisions", "with_missing", "mixed", "raw_changed",
        "ff_changed", "raw_mixed_changed", "ff_mixed_changed", "mean_raw_delta", "mean_ff_delta",
        "max_raw_delta", "max_ff_delta")


def probe(step, method, obs, estimate, dt):
    """Change only the actor input and keep the original scan in every motion constraint."""
    step2 = copy.copy(step)
    real = step.step(method, obs, estimate, dt)
    direct = link.action
    def actor(label, original):
        require(original is obs and label == method, "Intervention was not isolated")
        return direct(label, obs[:40] + [1.]*36)
    with patch.object(link, "action", actor):
        other = step2.step(method, obs, estimate, dt)
    return real, other


def measure(ticks, method, folder):
    # At each tick, branch the previous recorded state. Only the normal branch
    # feeds its limited command and position lead into the next replayed tick.
    actor = link.controller
    saved = actor.HERE
    actor.HERE = folder
    actor.actor.cache_clear()
    try:
        step = link.PlatformTracker()
        values = []
        for i, d in enumerate(ticks):
            obs = d["obs"]
            missing = [j for j, v in enumerate(obs[40:]) if not v]
            capped = any(v == 1 and obs[j] == 1 for j, v in enumerate(obs[40:]))
            require(d["i"] == i+1 and d["lidar"]["missing"] == missing, "Unmatched scan")
            a, b = probe(step, method, obs, d["est"], d["dt"])
            require(math.dist(a[0], d["raw"]) < EPS and math.dist(a[1], d["ff"]) < EPS
                    and a[3] == d["guard"], "Unmatched recorded request or command")
            da, dv = math.dist(a[0], b[0]), math.dist(a[1], b[1])
            if not missing:
                require(da == dv == 0, "Unmodified input changed output")
            values.append((bool(missing), bool(missing and capped), da, dv))
        return values
    finally:
        actor.HERE = saved
        actor.actor.cache_clear()


def formatted(rows):
    text = io.StringIO()
    out = csv.DictWriter(text, HEAD, lineterminator="\n")
    out.writeheader()
    out.writerows(rows)
    return text.getvalue()


def key(run, trial):
    return dict(run=run, layout=trial["layout"], method=trial["method"], ulog_sha256=trial["log_sha256"],
                decisions=str(trial["decision_count"]))


def summarize(values):
    changes = {}
    for col, field in [(2, "raw"), (3, "ff")]:
        diffs = [v[col] for v in values]
        changes.update({field+"_changed": str(sum(x > EPS for x in diffs)),
                        field+"_mixed_changed": str(sum(v[1] and v[col] > EPS for v in values)),
                        "mean_"+field+"_delta": f"{statistics.fmean(diffs):.8f}",
                        "max_"+field+"_delta": f"{max(diffs):.8f}"})
    return dict(with_missing=str(sum(v[0] for v in values)), mixed=str(sum(v[1] for v in values)), **changes)


def raw_table(pairs):
    root = (STUDY/"Runs").resolve()
    rows = []
    for run, rec in pairs:
        base = (root/run).resolve().parent
        capture = (base/rec["case_path"]/"capture").resolve()
        require(base.parent == root and capture.is_relative_to(base) and
                capture.parent.name == rec["layout"]+"+"+rec["method"].split("-")[0], "Unexpected capture")
        power = json.loads((capture/"power.json").read_bytes())
        ulog = (capture/power["ulog"]).resolve()
        require(ulog.parent == capture and ulog.suffix == ".ulg" and
                sha(ulog) == power["sha256"] == rec["log_sha256"], "ULog mismatch")
        expected = FIX if rec["method"] == "PPO" else HERE/"Prior"
        require(sha(base/"actor_v2.json") == sha(expected/"actor_v2.json"), "Different policy")
        ticks = [json.loads(line) for line in (capture/"decisions.jsonl").read_bytes().splitlines()]
        require(len(ticks) == rec["decision_count"], "Truncated input")
        values = measure(ticks, rec["method"].split("-")[0], base)
        summary = dict(**key(run, rec), **summarize(values))
        rows.append({k: summary[k] for k in HEAD})
    return rows

def verify(rows, pairs):
    require(len(pairs) == len(rows) == 36 and len({r["ulog_sha256"] for r in rows}) == 36,
            "Expected both six-layout Gazebo campaigns")
    for row, (run, rec) in zip(rows, pairs, strict=True):
        require(tuple(row) == HEAD and all(row[k] == v for k, v in key(run, rec).items()), "Wrong record")
        n, missing, mixed = (int(row[k]) for k in ("decisions", "with_missing", "mixed"))
        require(0 <= mixed <= missing <= n and missing <= rec["missing_sectors"] <= 35*missing
                and mixed <= rec["capped_returns"], "Invalid count of mixed exposures")
        for k, limit in [("raw", math.sqrt(8)), ("ff", 2.)]:
            total, overlap = int(row[k+"_changed"]), int(row[k+"_mixed_changed"])
            mean, high = float(row["mean_"+k+"_delta"]), float(row["max_"+k+"_delta"])
            require(0 <= overlap <= mixed and 0 <= total-overlap <= missing-mixed and
                    0 <= mean <= high <= limit+1.e-7 and mean*n+.00001 >= high and
                    (total == 0 or high >= EPS-1.e-8) and
                    (total > 0 or high <= EPS+1.e-8), "Invalid intervention summary")
            if rec["method"] != "PPO":
                require(mean == high == 0 and total == 0, "Control reacted to unseen flags")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", action="store_true", help="Recalculate on the original private state logs")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    pairs = list(sources(render.load(FIX/"Review.html"), None))
    table = FIX/"flag_response.csv"
    if args.raw:
        rows = raw_table(pairs)
    else:
        rows = list(csv.DictReader(io.StringIO(table.read_text(encoding="ascii"))))
    verify(rows, pairs)
    if args.check or not args.raw:
        require(formatted(rows) == table.read_text(encoding="ascii"), "Changed flag response table")
    else:
        with table.open("x", encoding="ascii", newline="") as f:
            f.write(formatted(rows))
    for name in ("APF", "PPO-frozen", "PPO"):
        values = [r for r in rows if r["method"] == name]
        print(name, {k: sum(int(r[k]) for r in values) for k in HEAD[4:11]})


if __name__ == "__main__":
    main()
