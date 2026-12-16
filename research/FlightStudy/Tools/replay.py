"""Build local simulation viewers using only exported, hash-checked evaluation paths.

The exported series have no raw ULogs or training state. Fresh flight measurements
are always checked against their own simulator logs, including when reusing the actor.
"""
from pathlib import Path
from collections import Counter
import argparse
import copy
import csv
import gzip
import hashlib
import json
import math
import os
import shutil
import sys
import tempfile

APP = Path(__file__).resolve().parents[1]
FIXTURES = APP / "Fixtures"
OUTPUT = APP / "Runs"
DEMO = OUTPUT / "study01"
sys.path[:0] = [str(APP / "Tools"), str(APP / "Guidance")]
from audit import BANK, ORDER, load_isaac, read, require, sha
import all_lab
import effect
import orbit
import publish
import review

MANIFEST = "88bd193e335429461db50a9bdea93b23437dccb036021173d026fc76207cf44e"
DATA = {"scene.json.gz":"isaac/episodes.json.gz",
        "sensitivity.json.gz":"sensitivity/episodes.json.gz",
        "actor_v2.json":"actor_v2.json", "winner.json":"winner.json"}
INPUTS = (*DATA.values(), "isaac/layouts.json", "isaac/manifest.json", "sensitivity/manifest.json")


def verify_fixtures():
    require(sha(FIXTURES / "manifest.json") == MANIFEST, "Unexpected replay manifest")
    for name, digest in read(FIXTURES / "manifest.json")["files"].items():
        require(sha(FIXTURES / name) == digest, "Changed replay file " + name)
    actor = read(FIXTURES / "actor_v2.json")
    winner = read(FIXTURES / "winner.json")
    require(sha(FIXTURES / "actor_v2.json") == winner["actor_sha256"] and
            actor["seed"] == winner["seed"] and actor["source_sha256"] == winner["model_sha256"],
            "Exported actor and source do not match")


def unpack(name):
    with gzip.open(FIXTURES / (name + ".json.gz")) as stream:
        return json.load(stream)


def encoded(obj):
    return (json.dumps(obj, separators=(",", ":"), allow_nan=False) + "\n").encode()


def put(path, obj):
    path.write_bytes(encoded(obj))


def inputs():
    for source, target in DATA.items():
        yield target, (FIXTURES / source).read_bytes()
    layouts = encoded(unpack("scene-layouts"))
    yield "isaac/layouts.json", layouts
    winner = read(FIXTURES / "winner.json")
    matrix = unpack("sensitivity")
    labels = sorted({r["controller"] for r in matrix})
    common = {"status":"completed", "replay":True, "selected":winner["seed"],
              "bank_sha256":hashlib.sha256(layouts).hexdigest()}
    for series, sub in (("scene","isaac"),("sensitivity","sensitivity")):
        files = {"episodes.json.gz":sha(FIXTURES / (series + ".json.gz"))}
        extra = {"models":labels}
        if series == "scene":
            files["layouts.json"] = common["bank_sha256"]
            extra = {"model":winner["model_sha256"]}
        yield sub + "/manifest.json", encoded(dict(common, files=files, **extra))


def verify_inputs(dest):
    verify_fixtures()
    for name, expected in inputs():
        require((dest / name).read_bytes() == expected, "Mismatch in exported input " + name)


def init_inputs(dest):
    require(dest.parent == OUTPUT and not dest.is_symlink(), "Use a new, local simulation study")
    verify_fixtures()
    for name, data in inputs():
        p = dest / name
        p.parent.mkdir(exist_ok=True, parents=True)
        with p.open("xb") as file:
            file.write(data)
    verify_inputs(dest)


def lab_view(dest, group, bank, actors, records):
    folder = dest / group
    folder.mkdir()
    is_factorial = group == "Ablation"
    data = "factorial" if is_factorial else "holdout"
    asset = FIXTURES / (data + ".json.gz")
    shutil.copyfile(asset, folder / "episodes.json.gz")
    rows = {(r["layout_id"], r["controller"]):r for r in records}
    layouts = {layout["id"]:(k, layout) for k, seq in bank.items() for layout in seq}
    require(len(rows) == len(records) == len(layouts) * len(actors), "Incomplete recorded matrix")
    require(len(rows) == (2544 if is_factorial else 720), "Unexpected comparison size")
    counts = Counter()
    with (folder / ("cells.csv" if is_factorial else "cases.csv")).open("w", newline="") as f:
        out = csv.writer(f)
        out.writerow(("layout", "split", "controller", "outcome", "nav_s", "exit_s"))
        for (key, method), r in rows.items():
            split, layout = layouts[key]
            require(method in actors and r["split"] == split and len(r["path"]) == r["steps"] + 1,
                    "Unexpected method, split or step count")
            require(math.dist(r["path"][0], layout["start"]) < .0001 and
                    abs(math.dist(r["path"][-1], layout["goal"]) - r["goal_distance_m"]) < .0001,
                    "Path does not match the layout")
            outcome = next(k for k in ("success","collision","timeout") if r[k])
            counts[method, split, outcome] += 1
            out.writerow((key, split, method, outcome, r["steps"]/10,
                          r["exit_step"]/10 if r["exit_step"] is not None else ""))
    put(folder/"summary.json", dict(replay=True, rows=len(rows),
        outcomes=[dict(controller=m, split=s, outcome=k, count=n)
                  for (m,s,k), n in sorted(counts.items())]))
    all_lab.display(folder/"Compare.html", False, bank, actors, rows, 27, sha(asset),
                    False, is_factorial, not is_factorial)


def write_views(dest):
    init_inputs(dest)
    primary = load_isaac(dest)
    sensitivity = unpack("sensitivity")
    winner = read(dest / "winner.json")
    flights = unpack("flights")
    require(len(flights) == 34, "Unexpected number of recorded flights")
    for profile, sub in (("registered",""), ("transfer","Transfer"), ("guidance","Guidance")):
        folder = dest / sub
        folder.mkdir(exist_ok=True)
        group = [r for r in flights if r["profile"] == profile]
        expected = ({(k,"APF-VG") for k in ORDER} if sub == "Guidance"
                    else {(k,m) for k in ORDER for m in ("APF","PPO")} | {(k,"PPO-v1") for k in ORDER[-2:]})
        require(len(group) == len(expected) and {(r["layout"],r["method"]) for r in group} == expected,
                "Unexpected pairing in " + profile)
        for row in group:
            row["case_path"] = "/".join(x for x in (sub, "study.json") if x)
            row["files"] = {}
        incidents = [r["layout"] + "+" + r["method"] for r in group if not r["integration_pass"]]
        table = dict(verified=True, replay=True, profile=profile, winner=winner,
                     frames="Gazebo ENU metres, times relative to navigation",
                     layouts=[BANK[key] for key in ORDER], flights=group, incidents=incidents,
                     integration_pass=len(group)-len(incidents))
        if sub == "Guidance":
            reference = dest / "Transfer/study.json"
            table.update(reference_sha256=sha(reference), reused=12)
            review.output(folder, table, reference)
        else:
            table.update(isaac=[r for r in primary if r["split"] == "paired"])
            put(folder / "study.json", table)
            put(folder / "rejected.json", incidents)
            put(folder / "probes.json", [])
            publish.export_views(folder, copy.deepcopy(table), DEMO.name, True)
    effect.report(dest)
    all_lab.build(dest, False)
    orbit.make(dest)
    selected = [dict(r, controller="short2-PPO-27") for r in primary if r["controller"] == "PPO"]
    shared = [dict(r, controller="short2-" + r["controller"]) for r in sensitivity]
    records = unpack("factorial") + selected + shared
    first = ["long2-PPO-27", "short2-PPO-27"]
    actors = first + sorted({r["controller"] for r in records} - set(first))
    lab_view(dest, "Ablation", read(dest/"isaac/layouts.json"), actors, records)
    lab_view(dest, "Replication", unpack("holdout-layouts"),
             ["APF-VG","PPO","APF","PPO-v1"], unpack("holdout"))


def fingerprint():
    sources = [APP / name for name in (
        "Tools/replay.py", "Tools/orbit.py", "Tools/publish.py", "Tools/all_lab.py", "Tools/effect.py",
        "Display/all.html.in", "Display/compare.html.in", "Display/Orbit.html.in",
        "Guidance/compare.html.in", "Guidance/review.py")]
    return {f.relative_to(APP).as_posix():sha(f) for f in sources}


def verify_cache():
    require(not DEMO.is_symlink() and DEMO.resolve()==DEMO and (DEMO/"replay-index.json").is_file(),
            "Reserved replay folder already exists. Preserve it and move it outside Runs before building.")
    manifest = read(DEMO/"replay-index.json")
    require(manifest["inputs"]==MANIFEST, "Different inputs in the reserved replay folder.")
    for key,digest in manifest["files"].items():
        path=(DEMO/key).resolve()
        require(path.is_relative_to(DEMO) and sha(path)==digest, "Changed rendered file "+key)
    verify_inputs(DEMO)
    return manifest


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--inputs-only", type=Path, help="Install the frozen actor and Isaac paths in a fresh study")
    p.add_argument("--open", action="store_true", help="Open the comparison after verification")
    args = p.parse_args()
    OUTPUT.mkdir(exist_ok=True)
    if args.inputs_only:
        dest = args.inputs_only.resolve()
        require(dest.parent == OUTPUT and dest != DEMO and (not dest.exists() or not any(dest.iterdir())),
                "Expected a fresh study folder beside study01")
        init_inputs(dest)
        print("Reused the selected actor and recorded Isaac evaluation. New PX4 runs require raw logs.")
        return
    verify_fixtures()
    cache = verify_cache() if DEMO.exists() else None
    if not cache or cache["code"] != fingerprint():
        if cache:
            # Only migrate a pristine generated preview. Never move a measured study.
            paths=list(DEMO.rglob("*"))
            require(all(p.resolve()==p and not p.is_symlink() for p in paths), "Linked preview item")
            require({p.relative_to(DEMO).as_posix() for p in paths if p.is_file()} ==
                    set(cache["files"]) | {"replay-index.json"} and read(DEMO/"study.json").get("replay") is True,
                    "Preserve additional local files and move the existing preview aside before rebuilding.")
        tmp = Path(tempfile.mkdtemp(prefix="preview-", dir=OUTPUT))
        write_views(tmp)
        files = {f.relative_to(tmp).as_posix():sha(f) for f in sorted(tmp.rglob("*")) if f.is_file()}
        put(tmp/"replay-index.json", dict(inputs=MANIFEST, files=files, code=fingerprint()))
        previous=tmp.with_name(tmp.name+"-previous")
        if cache:
            require(verify_cache()==cache, "Preview changed during rebuild")
            DEMO.rename(previous)
            print("Previous verified preview preserved at",previous)
        try:
            tmp.rename(DEMO)
        except OSError:
            if cache and not DEMO.exists():
                previous.rename(DEMO)
            raise
        require(verify_cache()["code"]==fingerprint(), "Changed viewer while building preview")
    print("Recorded replay ready. No simulator was started. Open", DEMO / "Compare.html")
    if args.open:
        import webbrowser
        webbrowser.open((DEMO / "Compare.html").as_uri())


if __name__ == "__main__":
    main()
