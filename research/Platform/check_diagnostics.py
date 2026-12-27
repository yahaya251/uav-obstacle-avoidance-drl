"""Verify public or local diagnostic rows without importing Kit or running a simulation."""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FIXTURES = HERE / "Fixtures"
sys.path.insert(0, str(HERE))
from evaluate import actors
from escape_protocol import sha
from mechanisms import CELLS, DT, HORIZON
from dropout_test import EXPOSURES, RNG_SEED
from compare_training import VALIDATION_RNG, compare
import platform_model as pm

OUTCOMES = ("success", "timeout", "collision")


def require(ok, text):
    if not ok:
        raise ValueError(text)


def table(path, digest):
    require(sha(path) == digest, f"Changed diagnostic data: {path.name}")
    with path.open(encoding="ascii", newline="") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        steps, result = int(row["steps"]), row["outcome"]
        require(1 <= steps <= HORIZON and 0 <= int(row["hold_steps"]) <= steps and
                result in OUTCOMES and (result != "timeout" or steps == HORIZON) and
                math.isfinite(float(row["min_clearance_m"])), "Inconsistent terminal record")
    return rows


def fault_matrix(rows, names, seeds):
    entries = set()
    for r in rows:
        label, mode, seed = r["method"], r["condition"], int(r["layout_seed"])
        require(r["layout"].endswith("-"+str(seed)), "Seed mismatch")
        count = int(r["changed_flags"])
        require(0 <= count <= (0 if mode == "original" else int(mode[-1]))*int(r["steps"]), "Edit count")
        entries.add((label, mode, seed))
    require(len(entries) == len(rows) and entries == {
        (name, mode, seed) for name in names for mode in EXPOSURES for seed in seeds}, "Fault matrix changed")
    return {name: {mode: {outcome: sum(r["method"] == name and r["condition"] == mode and
                r["outcome"] == outcome for r in rows) for outcome in OUTCOMES} for mode in EXPOSURES}
                for name in names}


def check_holds(panel, info, rows):
    detail = json.loads((panel/"held.json").read_bytes())
    require(detail["diagnostic"] == sha(HERE/"explain_loss.py") and
            detail["source"] == info["sha256"] and detail["matched"] == 200, "Different hold panel")
    outcomes = [r for r in rows if r["method"] == "PPO" and r["condition"] == "stuck3"
                and r["outcome"] == "timeout"]
    require(len(outcomes) == len(detail["timeouts"]), "Timeout count")
    for r, e in zip(outcomes, detail["timeouts"], strict=True):
        require(r["layout"] == e["layout"] and int(r["hold_steps"]) == e["holds"]
                and e["hidden"] == [(e["hidden"][1]+k)%36 for k in (-1,0,1)]
                and e["consecutive_to_horizon"] == bool(e["holds"] and
                e["first"]["tick"]+e["holds"]-1 == HORIZON), "Hold count or timing")
        for edge in [e["first"], e["last"]]:
            if not edge:
                require(e["holds"] == 0, "Missing endpoint")
                continue
            require(edge["cone"] == [(edge["sector"]+k)%36 for k in (17,18,19)]
                    and set(edge["observed"]) <= set(edge["cone"])
                    and set(edge["observed"]).isdisjoint(e["hidden"])
                    and ("unseen_cone" in edge["reasons"]) == (len(edge["observed"]) < 3)
                    and 0 <= edge["nearest_m"] <= pm.STOP+1e-6, "Invalid hold explanation")
    print("Checked sustained-loss timeout details against", len(outcomes), "failures")


def check(study):
    published = study == FIXTURES
    paths = actors(study)
    fingerprints = {k:sha(p) for k,p in paths.items() if p}
    mech, fresh = (study, study) if published else (study/"mechanisms", study/"fresh")
    summary = json.loads((mech/"summary.json").read_bytes())
    noise = json.loads((fresh/"loss.json").read_bytes())
    for meta, script in ((summary, "mechanisms.py"), (noise, "dropout_test.py")):
        require(meta["script"] == sha(HERE/script) and meta["actors"] == fingerprints and
                meta["platform_sha256"] == pm.SPEC_HASH, "Inconsistent diagnostic provenance")
    require(summary["dt"] == DT and summary["horizon"] == HORIZON and
            summary["kit_matched"] == 212, "Missing 40D/76D cross-check")
    matrix = table(mech/"diagnostics.csv", summary["sha256"])
    groups = dict(paired=[50000,50001,50003,50012,50004,50009], standard=range(90000,90060),
                  varied=range(91000,91040), new_standard=range(92000,92100), new_varied=range(93000,93100))
    index = {(r["split"], int(r["seed"]), r["cell"]):r for r in matrix}
    require(len(index) == len(matrix) == summary["rows"] == 1530, "Wrong mechanism sample")
    for split, seeds in groups.items():
        for cell in CELLS:
            data = [index[split,s,cell] for s in seeds]
            counts = Counter(r["outcome"] for r in data)
            meta = summary["counts"][split][cell]
            require(all(counts[k] == meta[k] for k in OUTCOMES) and meta["n"] == len(data)
                    and all(sum(int(r[k]) for r in data) == meta[k] for k in ("steps","hold_steps","retreat_steps")),
                    "Mechanism counts")
            for r in data:
                n = int(r["steps"])
                require(r["layout"] == r["family"]+"-"+r["seed"] and 0 <= float(r["path_m"]) <= n*DT+1e-4
                        and 0 <= int(r["retreat_steps"]) <= n-int(r["hold_steps"])
                        and (not cell.endswith("hold") or not int(r["retreat_steps"])), "Motion counters")
                if r["outcome"] == "success":
                    require(float(r["final_goal_m"]) <= pm.NAV["goal_m"]+1e-5, "Unverified arrival")
            if cell == "current_retreat":
                require(all(0 <= int(r["changed_actions"]) <= int(r["steps"]) for r in data)
                        and 0 < sum(int(r["changed_actions"]) for r in data) == meta["changed_actions"]
                        and abs(sum(float(r["sum_change_m_s"]) for r in data)/meta["steps"]
                                - meta["mean_change_m_s"]) < 1e-7, "Flag probe")
    require(noise["rng_seed"] == RNG_SEED and noise["layout_banks"] == [94000, 95000] and
            noise["conditions"] == list(EXPOSURES), "Independent fault panel")
    loss = table(fresh/"loss.csv", noise["sha256"])
    require(len(loss) == noise["rows"] == 2800, "Unpaired loss panel")
    scores = fault_matrix(loss, paths.keys()-{"APF"}, [*range(94000,94100), *range(95000,95100)])
    if published or (fresh/"held.json").is_file():
        check_holds(fresh, noise, loss)
    if published:
        import render
        package = render.load(FIXTURES/"Review.html")
        for item in package["isaac"]["cases"]:
            if item["method"] == "APF":
                continue
            key = (item["split"], int(item["layout"].rsplit("-",1)[1]),
                   "current_retreat" if item["method"] == "PPO" else "prior_retreat")
            r = index[key]
            require(r["layout"] == item["layout"] and r["outcome"] == item["outcome"] and
                    int(r["steps"]) == item["steps"] and int(r["retreat_steps"]) == item["retreat_steps"]
                    and int(r["hold_steps"]) == item["guard_steps"] and
                    abs(float(r["path_m"])-item["path_m"]) <= .00011, "Mismatch with published Kit result")
        meta = json.loads((study/"validation.json").read_bytes())
        valid = table(study/"validation.csv", meta["csv_sha256"])
        val_scores = fault_matrix(valid, ("A","B"), [*range(10000,10020), *range(12000,12040)])
        chosen = compare(val_scores)
        require(meta["scores"] == val_scores and chosen == meta["selected"] and
                meta["actors"][chosen]["actor"] == fingerprints["PPO"] and
                meta["actors"][chosen]["validation"] == package["selection"]["scores"] and
                meta["rng_seed"] == VALIDATION_RNG and meta["script"] == sha(HERE/"compare_training.py")
                and meta["perturbations"] == noise["script"], "Selection rule mismatch")
        print("Verified 840 validation decisions at episode level across 60 unique layouts")
    print("Verified 1,530 diagnostic and 2,800 partial-loss episodes. No new simulation.")
    print("Fresh panel arrivals", {k:r["success"] for k,r in scores["PPO"].items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=FIXTURES)
    check(parser.parse_args().study.resolve())
