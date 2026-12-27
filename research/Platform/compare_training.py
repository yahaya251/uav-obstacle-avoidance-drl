"""Choose between two locked, validation-selected coverage actors. No test layouts."""

import argparse
from collections import Counter
import csv
import io
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from evaluate import actors
from escape_protocol import layouts, sha
import dropout_test as loss

VALIDATION_RNG = 80171


def compare(scores):
    a, b = scores["A"], scores["B"]

    def total(group, key):
        return sum(group[k][key] for k in loss.EXPOSURES[1:])

    # All the nominal validation cases already succeed for A. Keep A on a tie.
    prefer = (b["original"]["success"] >= a["original"]["success"] and
              b["original"]["collision"] <= a["original"]["collision"] and
              total(b, "collision") <= total(a, "collision") and
              total(b, "success") > total(a, "success"))
    return "B" if prefer else "A"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--pilot", type=Path, required=True)
    p.add_argument("--candidate", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--device", default="cuda:0")
    args = p.parse_args()
    if args.output.exists():
        p.error("Use a new output folder")
    from uav_isaac import use_qingyun
    use_qingyun()
    import torch
    torch.set_num_threads(1)

    pool = layouts("validation") + layouts("variation")
    assert len(pool) == 60 and len({r["layout_seed"] for r in pool}) == 60
    loss.RNG_SEED = VALIDATION_RNG
    models = {"A": actors(args.pilot)["PPO"], "B": actors(args.candidate)["PPO"]}
    mapping = {"PPO-frozen": "A", "PPO": "B"}
    pairs = {name:models[key] for name,key in mapping.items()}
    observations = []
    for row in loss.trials(pool, pairs, args.device):
        row["method"] = mapping[row["method"]]
        observations.append(row)
    scores, digests = {}, {}
    for name, path in models.items():
        winner = json.loads(path.with_name("winner.json").read_bytes())
        if winner["actor_sha256"] != sha(path) or winner["input_width"] != 76:
            raise ValueError("Unexpected model")
        digests[name] = dict(actor=sha(path), seed=winner["seed"], validation=winner["scores"])
        scores[name] = {}
        for mode in loss.EXPOSURES:
            cases = [r for r in observations if r["method"] == name and r["condition"] == mode]
            counts = Counter(r["outcome"] for r in cases)
            if len(cases) != len(pool):
                raise ValueError("Incomplete follow-up validation")
            scores[name][mode] = {k:counts[k] for k in ("success","timeout","collision")}
        if scores[name]["original"]["success"] != winner["scores"][0]["successes"]:
            raise ValueError("Nominal validation failed to reproduce")
    data = io.StringIO()
    out = csv.DictWriter(data, fieldnames=list(observations[0]), lineterminator="\n")
    out.writeheader()
    out.writerows(observations)
    args.output.mkdir(parents=True, exist_ok=False)
    csv_path = args.output/"validation.csv"
    csv_path.write_bytes(data.getvalue().encode("ascii"))
    evidence = dict(scope="Same 60 validation layouts with 6 synthetic perturbations plus nominal",
                    rng_seed=VALIDATION_RNG, scores=scores, actors=digests, selected=compare(scores),
                    csv_sha256=sha(csv_path), script=sha(Path(__file__)), perturbations=sha(HERE/"dropout_test.py"))
    (args.output/"validation.json").write_text(json.dumps(evidence, indent=2)+"\n", encoding="ascii", newline="\n")
    print("Selected", evidence["selected"], "by perturbed validation")


if __name__ == "__main__":
    main()
