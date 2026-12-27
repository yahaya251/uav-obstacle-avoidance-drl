"""Compare outcomes on the same layouts and perturbation schedules. No new simulation."""
import argparse
from collections import Counter
import csv
import io
import json
from pathlib import Path
import statistics
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import kit_loss as kit
from evaluate import banks
from escape_protocol import layouts
from kit_loss import METHODS, EXPOSURES, DT, require


def unique_designs(panel, previous):
    def shape(item):
        return json.dumps([item[f] for f in ("start", "goal", "obstacles")], allow_nan=False)
    seen = {shape(item) for item in previous}
    seeds = {item["layout_seed"] for item in previous}
    for item in panel:
        key = shape(item)
        seed = item["layout_seed"]
        require(key not in seen and seed not in seeds, "Repeated layout or seed in loss panel")
        seen.add(key)
        seeds.add(seed)


def paired(rows, selected, condition):
    # Pair on geometry and the intervention recipe. Later observations may differ.
    records = {(v["layout"], v["method"]): v for v in rows
               if v["condition"] == condition and v["layout"] in selected}
    require(set(records) == {(k, m) for k in selected for m in METHODS}, "Incomplete family")
    def success(k, m):
        return records[k, m]["outcome"] == "success"
    _, old, new = METHODS
    pairs = [(k, success(k, old), success(k, new)) for k in selected]
    joint = [k for k, a, b in pairs if a and b]
    def delta(k):
        return int(records[k, old]["steps"]) - int(records[k, new]["steps"])
    counts = Counter((a, b) for _, a, b in pairs)
    return [len(selected), *(sum(success(k, m) for k in selected) for m in METHODS),
            counts[True, True], counts[True, False], counts[False, True], counts[False, False],
            f"{statistics.fmean(map(delta, joint))*DT:.6f}" if joint else ""]


def results(rows, panel):
    keys = [(r["layout"], r["method"], r["condition"]) for r in rows]
    names = [r["id"] for r in panel]
    require(len(names) == len(set(names)) == 200 and len(keys) == len(set(keys)) == 4200
            and set(keys) == {(k, m, c) for k in names for m in METHODS for c in EXPOSURES},
            "Missing or duplicate observation")
    families = sorted({v["family"] for v in panel})
    sets = {f: [v["id"] for v in panel if v["family"] == f] for f in families}
    require(len(sets) == 6 and sorted(map(len, sets.values())) == [20]*5+[100], "Layout mix changed")
    table = io.StringIO()
    writer = csv.writer(table, lineterminator="\n")
    writer.writerow(["condition", "family", "layouts", "apf", "prior", "new", "both_ppo",
                     "prior_only", "new_only", "neither_ppo", "joint_prior_minus_new_s"])
    for c in EXPOSURES:
        totals = paired(rows, names, c)
        groups = [(f, paired(rows, ids, c)) for f, ids in sets.items()]
        require(all(sum(v[i] for f, v in groups) == totals[i] for i in range(8)), "Totals disagree")
        for family, values in [("all", totals), *groups]:
            writer.writerow([c, family, *values])
    return table.getvalue()


def run(study, check):
    target = study/"kit-loss" if study != kit.FIX else kit.FIX
    ref = study/"fresh" if study != kit.FIX else kit.FIX
    kit.check(study, ref, target)
    panel = kit.bank()
    sources = [layouts(k) for k in ("train", "augmented", "validation", "variation")]
    unique_designs(panel, [v for group in [*sources, *banks().values()] for v in group])
    matrix = results(kit.load_csv(target/"kit_loss.csv"), panel)
    path = target/"loss_pairs.csv"
    if check:
        require(path.read_text(encoding="ascii") == matrix, "Incorrect paired outcomes")
    else:
        with path.open("x", encoding="ascii", newline="") as stream:
            stream.write(matrix)
    print("Verified paired outcomes by family on 200 separate geometries and seven conditions.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--study", type=Path, default=kit.FIX)
    p.add_argument("--check", action="store_true")
    args = p.parse_args()
    run(args.study.resolve(), args.check)
