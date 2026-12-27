"""Derive within-seed comparisons from checked post-selection component rows."""
import argparse
import csv
import io
from pathlib import Path
from statistics import fmean
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from components import check, KIND, EXPOSURES, SEEDS, FIX, HORIZON


def contrasts(rows):
    """Keep each layout as the pairing key. Never pool faults or training seeds."""
    index = {}
    for row in rows:
        key = int(row["seed"]), row["condition"], row["model"]
        trials = index.setdefault(key, {})
        if row["layout"] in trials:
            raise ValueError("Repeated component cell")
        trials[row["layout"]] = row

    for seed in SEEDS:
        for condition in EXPOSURES:
            selected = index[seed, condition, "combined"]
            for variant in KIND:
                group = index[seed, condition, variant]
                if len(group) != 200 or group.keys() != selected.keys():
                    raise ValueError("Component comparison needs all 200 matched layouts")
                gains = losses = neither = both = 0
                times = []
                for key, trial in group.items():
                    left = trial["outcome"] == "success"
                    right = selected[key]["outcome"] == "success"
                    gains += right and not left
                    losses += left and not right
                    neither += not left and not right
                    both += left and right
                    if left and right:
                        times.append(int(selected[key]["steps"])-int(trial["steps"]))
                counts = {k:sum(r["outcome"] == k for r in group.values())
                          for k in ("success", "timeout", "collision")}
                if (both + losses != counts["success"] or sum(counts.values()) != len(group)
                        or both+gains+losses+neither != len(group)):
                    raise ValueError("Unbalanced pairing")
                mean = fmean(int(row["steps"]) for row in group.values())
                if not 1 <= mean <= HORIZON:
                    raise ValueError("Invalid episode duration")
                yield dict(seed=seed, condition=condition, variant=variant, n=len(group), **counts,
                           mean_steps_all=round(mean, 5), both_arrive=both, combined_only=gains,
                           variant_only=losses, neither_arrives=neither,
                           paired_mean_steps_combined_minus_variant=round(fmean(times), 5) if times else "")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--panel", type=Path, default=FIX)
    parser.add_argument("--study", type=Path, default=FIX)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    check(args.panel, args.study)
    with (args.panel/"components.csv").open(encoding="ascii", newline="") as stream:
        result = list(contrasts(csv.DictReader(stream)))
    target = args.panel/"contrasts.csv"
    out = io.StringIO()
    writer = csv.DictWriter(out, fieldnames=tuple(result[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(result)
    if args.check:
        if target.read_bytes() != out.getvalue().encode("ascii"):
            raise ValueError("Changed paired comparison")
    else:
        with target.open("xb") as stream:
            stream.write(out.getvalue().encode("ascii"))
    print("Checked", len(result), "seed-specific comparisons with all outcomes retained.")


if __name__ == "__main__":
    main()
