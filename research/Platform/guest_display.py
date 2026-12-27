"""Prepare a checked navigation replay for the local Ubuntu simulation desktop."""

import argparse
import hashlib
import io
from pathlib import Path
import sys
import tarfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from render import load, extract
from study import compact
from platform_model import PROFILE


def create(page, output, study):
    result = load(page, study)
    # Store navigation positions, no flight commands, actor, shell settings or credentials.
    pairs = []
    layouts = list(result["layouts"])
    cases = list(result["gazebo"]["cases"])
    extra = (page.parent if page.parent.name == "Fixtures" else study/"transfer")/"Transfer.html"
    runs = dict(result["runs"])
    if extra.exists():
        from regression import validate
        record = extract(extra)
        validate(record, result)
        layouts.extend(record["layouts"].values())
        cases.extend(record["gazebo"])
        runs["regression"] = record["run"]+"/regression"
    for row in cases:
        if row["method"] in ("APF", "PPO"):
            fields = {n: row[n] for n in ("layout", "method", "nav_s", "outcome", "integration_pass")}
            pairs.append(dict(**fields, trace=[p + ["nav"] for p in row["trace"]]))
    if len(layouts) not in (6, 9) or len(pairs) != 2*len(layouts):
        raise ValueError("Invalid replay inventory")
    data = dict(verified=True, profile="qingyun2", layouts=layouts, flights=pairs,
                vehicle=PROFILE, platform_sha256=result["platform_sha256"], runs=runs)
    files = {"pairs.json": compact(data).encode("ascii"), "desktop.sh": (HERE / "desktop.sh").read_bytes()}
    for key in ("build.sh", "run.sh", "play.py", "QingyunReplay.cc",
                "FixedView.hh", "QingyunReplay.qml", "Overlay.qml"):
        files[key] = (HERE / "Replay" / key).read_bytes()
    for key in ("arena.py", "screen.py"):
        files[key] = (HERE.parent / "CrossSim/Guest" / key).read_bytes()
    files["checksums"] = "".join(hashlib.sha256(b).hexdigest()+"  "+name+"\n"
                                   for name, b in files.items()).encode("ascii")
    with tarfile.open(output, "x:gz") as bundle:
        for name, raw in files.items():
            info = tarfile.TarInfo("Display/" + name)
            info.mode, info.size = 0o600, len(raw)
            bundle.addfile(info, io.BytesIO(raw))
    print("Packed", len(pairs), "recorded tracks for", len(layouts), "APF and PPO replay scenes.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--page", type=Path, default=HERE / "Fixtures/Review.html")
    parser.add_argument("--study", type=Path, default=HERE / "Fixtures")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    create(args.page, args.output, args.study.resolve())
