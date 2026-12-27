"""Rebuild exactly the three previously stalled rooms, without editing CrossSim."""
from hashlib import sha256
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
CROSS = ROOT / "research" / "CrossSim" / "Policy"
sys.path.insert(0, str(ROOT / "isaac_lab"))
from escape_protocol import stress_layout

SEEDS = (91000, 91005, 91020)
ORIGINAL = "fa41e3e391b7b3d67f55fe8cf0305ca133177c8e6bdae1a8a5d3d4f687f3121b"
EXPECTED = "3b14116afb93aadfe3650e97f552b1fefcf21f2da1b13e1302c8705dfab36b98"


def payload():
    layouts = {row["id"]: row for row in map(stress_layout, SEEDS)}
    raw = json.dumps(layouts, allow_nan=False, separators=(",", ":")).encode("ascii")
    if sha256(raw).hexdigest() != EXPECTED or sha256((CROSS/"layouts.json").read_bytes()).hexdigest() != ORIGINAL:
        raise ValueError("The reference geometry has changed")
    code = (CROSS/"frozen.py").read_bytes()
    if code.count(ORIGINAL.encode()) != 1:
        raise ValueError("Unexpected layout checksum in frozen.py")
    # The guest gets a copy of the original reader bound only to these three rooms.
    return {"layouts.json": raw, "frozen.py": code.replace(ORIGINAL.encode(), EXPECTED.encode())}


def bank():
    return json.loads(payload()["layouts.json"])


def prepare(folder, cases):
    layouts = bank()
    jobs = cases.split(",")
    if len(set(jobs)) != len(jobs) or not set(jobs) <= {f"{k}+{m}" for k in layouts for m in ("APF", "PPO")}:
        raise ValueError("Unregistered regression cases")
    for name, raw in payload().items():
        with (folder/name).open("xb") as file:
            file.write(raw)


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("cases")
    args = parser.parse_args()
    prepare(args.folder, args.cases)
