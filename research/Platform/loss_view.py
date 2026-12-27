"""Build and verify a self-contained replay of all sensor-loss trajectories."""
import argparse
from base64 import b64decode, b64encode
import gzip
import hashlib
import json
import math
from pathlib import Path
import struct
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import kit_loss as kit
import render
from check_diagnostics import check_holds
from kit_loss import EXPOSURES, METHODS, require, sha


def pack(path):
    """Keep the first x,y in integer mm and signed byte increments at 10 Hz."""
    points = [(round(x * 1000), round(y * 1000)) for x, y in path]
    data = bytearray(struct.pack("<hh", *points[0]))
    for (x, y), (u, v) in zip(points, points[1:]):
        dx, dy = u-x, v-y
        require(dx*dx + dy*dy <= 102**2, "Unexpected jump")
        data.extend((dx+128, dy+128))
    return b64encode(data).decode("ascii")


def decode(record):
    data = b64decode(record, validate=True)
    require(6 <= len(data) <= 484 and len(data) % 2 == 0, "Bad replay path")
    x, y = struct.unpack_from("<hh", data)
    result = [(x, y)]
    for i in range(4, len(data), 2):
        dx, dy = data[i]-128, data[i+1]-128
        require(dx*dx + dy*dy <= 102**2, "Playback jump")
        x, y = x+dx, y+dy
        require(max(abs(x), abs(y)) <= 6000, "Left the room")
        result.append((x, y))
    return result


def generate(paths):
    lookup, index = {}, []
    for p in paths:
        key = pack(p)
        if key not in lookup:
            lookup[key] = len(lookup)
        index.append(lookup[key])
    return dict(paths=list(lookup), index=index)


def metadata(kit_dir, panel):
    report = json.loads((kit_dir/"kit_loss.json").read_bytes())
    rows = kit.load_csv(kit_dir/"kit_loss.csv")
    info = json.loads((panel/"loss.json").read_bytes())
    held = json.loads((panel/"held.json").read_bytes())
    check_holds(panel, info, kit.load_csv(panel/"loss.csv"))
    values = [[r["outcome"], int(r["steps"]), int(r["hold_steps"]), int(r["retreat_steps"]),
               int(r["changed_flags"]), float(r["min_clearance_m"]), float(r["goal_m"])] for r in rows]
    # Canonical display precision keeps libm differences out of the viewer.
    def mm(point):
        return [round(1000 * v) for v in point]
    layouts = [dict(id=l["id"], start=mm(l["start"]), goal=mm(l["goal"]),
                    posts=[mm(p) for p in l["obstacles"]]) for l in kit.bank()]
    return dict(layouts=layouts, rows=values, methods=list(METHODS), conditions=list(EXPOSURES),
                holds=held["timeouts"], dt=kit.DT, csv=report["csv"], sha256=report["paths"],
                seed=report["setup"]["rank_seed"], actors=report["setup"]["actors"])


def validate(data, expected):
    require(set(data) == set(expected) | {"paths", "index"}
            and all(data[k] == v for k, v in expected.items()), "Unexpected source data")
    pool = data["paths"]
    lookup = data["index"]
    require(len(lookup) == len(data["rows"]) == 4200 and len(data["layouts"]) == 200 and
            len(set(pool)) == len(pool) and all(type(k) is int for k in lookup) and
            list(dict.fromkeys(lookup)) == list(range(len(pool))), "Invalid path references")
    paths = [decode(s) for s in pool]
    for j, (key, score) in enumerate(zip(lookup, data["rows"], strict=True)):
        p = paths[key]
        layout = data["layouts"][j % 200]
        require(list(p[0]) == layout["start"] and len(p) == score[1]+1 and
                abs(math.dist(p[-1], layout["goal"])/1000 - score[6]) < .0015, "Pose mismatch")
    for h in data["holds"]:
        if not h["consecutive_to_horizon"]:
            continue
        i = next(j for j, r in enumerate(data["layouts"]) if r["id"] == h["layout"])
        k = (METHODS.index("PPO") * len(EXPOSURES) + EXPOSURES.index("stuck3")) * 200 + i
        p = paths[lookup[k]]
        q = h["first"]
        require(len(set(p[q["tick"]-1:])) == 1 and data["rows"][k][0] == "timeout"
                and math.dist(p[-1], [1000*z for z in q["position_m"]]) < 1.,
                "Hold does not match the recorded path")


def receipt(data):
    """Bind each displayed trajectory to the raw-derived row order at export."""
    h = hashlib.sha256()
    points = 0
    for key in data["index"]:
        packed = b64decode(data["paths"][key], validate=True)
        h.update(struct.pack("<I", len(packed)))
        h.update(packed)
        points += len(packed)//2 - 1
    return dict(schema="loss-replay/1", archive_sha256=data["sha256"], csv_sha256=data["csv"],
                samples=points, trajectories=len(data["index"]), mm_path_sha256=h.hexdigest())


def page(data):
    template = (HERE/"Loss.html.in").read_text(encoding="utf8")
    require(template.count("__DATA__") == 1, "Wrong replay template")
    return template.replace("__DATA__", json.dumps(data, ensure_ascii=True, allow_nan=False,
                                                   separators=(",", ":")).replace("<", "\\u003c"))


def run(args):
    study = args.study.resolve() if args.study else kit.FIX
    folder = study/"kit-loss" if args.study else study
    panel = study/"fresh" if args.study else study
    target = args.output or folder/"Loss.html"
    kit.check(study, panel, folder)
    expected = metadata(folder, panel)
    if args.study:
        archive = folder/"paths.json.gz"
        require(sha(archive) == expected["sha256"], "Different raw trace archive")
        with gzip.open(archive) as src:
            paths = json.load(src)
        kit.validate_paths(kit.load_csv(folder/"kit_loss.csv"), paths, kit.bank())
        record = dict(**expected, **generate(paths))
    else:
        record = render.extract(target)
    validate(record, expected)
    receipt_path = target.with_name(target.stem + ".paths.json")
    expected_receipt = receipt(record)
    if args.check or not args.study:
        require(json.loads(receipt_path.read_bytes()) == expected_receipt, "Changed path contents")
        require(target.read_text(encoding="utf8") == page(record), "Changed loss review")
    else:
        require(not receipt_path.exists(), "Existing receipt")
        with target.open("x", encoding="utf8", newline="\n") as out:
            out.write(page(record))
        with receipt_path.open("x", encoding="ascii", newline="\n") as out:
            json.dump(expected_receipt, out, indent=2, allow_nan=False)
            out.write("\n")
    print("Verified 4,200 Isaac Lab paths in the offline loss review.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, help="Local study containing original Kit traces")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--check", action="store_true")
    run(parser.parse_args())
