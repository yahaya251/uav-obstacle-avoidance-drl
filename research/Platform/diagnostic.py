"""Verify one private Qingyun-2 software-in-the-loop diagnostic outside the study."""

import argparse
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from study import ORDER, collect, compact, flight, read, require, selection


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, required=True)
    parser.add_argument("--case", required=True, choices=[f"{key}+{method}" for key in ORDER
                                                        for method in ("APF", "PPO")])
    args = parser.parse_args()
    base = args.study.resolve()
    selection(base)
    batch = base / "single"
    require(read(batch / "jobs.json") == [args.case], "Expected exactly one diagnostic")
    folder, = collect(base, batch)
    layout, method = args.case.split("+")
    record = flight(folder, base, method)
    require(record["layout"] == layout and record["integration_pass"], "Unverified control loop")
    report = dict(scope="Excluded from comparison results", flight=record)
    result = batch / "diagnostic.json"
    if result.exists():
        require(read(result) == report, "Diagnostic changed")
    else:
        with result.open("x", encoding="ascii") as stream:
            stream.write(compact(report) + "\n")
    print("Verified one simulation diagnostic. Excluded from the evaluation. Report:", result)


if __name__ == "__main__":
    main()
