"""Independently score Gazebo on the three previously stalled Isaac Lab layouts."""
import argparse
import csv
import io
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import render
import study as st
from regression_geometry import bank, EXPECTED

FIELDS = ("layout", "method", "outcome", "nav_s", "exit_s", "post_exit_s", "goal_m", "path_m",
          "min_clearance_m", "retreat_steps", "guard_steps", "decision_count", "px4_moving_refs",
          "contacts", "integration_pass", "missing_sectors", "capped_returns", "log_sha256")


def kit_rows(main):
    layouts = bank()
    src = main["isaac"]
    matched = {r["id"]: r for r in src["other_layouts"] if r["id"] in layouts}
    st.require(matched == layouts, "Different room geometry")
    rows = []
    rest = [r for r in src["cases"] if r["split"] != "paired"]
    for case, path in zip(rest, src["paths_mm"], strict=True):
        if case["layout"] not in layouts:
            continue
        trace = [[round(i*st.DT, 2), x/1000, y/1000] for i, (x, y) in enumerate(path)]
        rows.append(dict(case, nav_s=round(case["steps"]*st.DT, 2), trace=trace))
    return rows


def acquire(root, main):
    prior = root.with_name(root.name+"-prior")
    old = st.read(HERE/"Prior/winner.json")
    selected = st.selection(root)
    st.require(selected == main["selection"] and st.read(prior/"winner.json") == old and
               st.sha(prior/"actor_v2.json") == old["actor_sha256"], "Wrong controller")
    st.require(main["runs"]["current"] == root.name+"/retrained", "Wrong primary run")
    flights = []
    for base, names in ((prior, ("APF", "PPO")), (root, ("PPO",))):
        folder = base/"regression"
        jobs = [key+"+"+m for key in bank() for m in names]
        st.require(st.read(folder/"jobs.json") == jobs, "Unexpected job order")
        for case in st.collect(base, folder):
            name = case.name.split("+")[1]
            if base == prior and name == "PPO":
                name = "PPO-frozen"
            flights.append(st.flight(case, base, name, regression=True))
    return dict(schema="qingyun-regression/1", geometry_sha256=EXPECTED, layouts=bank(),
                platform_sha256=st.pm.SPEC_HASH, run=root.name, actor_sha256=selected["actor_sha256"],
                prior_actor_sha256=old["actor_sha256"], isaac=kit_rows(main), gazebo=flights,
                counts=st.summarize(flights))


def validate(data, main):
    layouts = bank()
    expected = {(k, m) for k in layouts for m in st.METHODS}
    runs = [main]
    if "replication" in main:
        runs.append(main["replication"])
    primary = [r for run in runs for r in run["gazebo"]["cases"]]
    st.require(data["schema"] == "qingyun-regression/1" and data["layouts"] == layouts
               and data["geometry_sha256"] == EXPECTED and data["platform_sha256"] == st.pm.SPEC_HASH
               and data["actor_sha256"] == main["selection"]["actor_sha256"]
               and data["prior_actor_sha256"] == st.read(HERE/"Prior/winner.json")["actor_sha256"]
               and data["run"]+"/retrained" in {r["runs"]["current"] for r in runs}, "Unmatched experiment")
    for label in ("isaac", "gazebo"):
        rows = data[label]
        st.require(len(rows) == 9 and {(r["layout"], r["method"]) for r in rows} == expected,
                   "Incomplete regression matrix")
    st.require(data["isaac"] == kit_rows(main), "Isaac data do not correspond to original records")
    gaz = data["gazebo"]
    st.check_paths("Gazebo", gaz, layouts)
    st.require(st.summarize(gaz) == data["counts"], "Totals mismatch")
    st.require(len({r["log_sha256"] for r in gaz+primary}) == len(primary)+9, "Reused log")
    for k in ("firmware", "pace", "observer", "lidar_binary_sha256", "platform_sha256", "stack"):
        st.require(all(v[k] == primary[0][k] and v[k] for v in gaz), "Different Gazebo stack "+k)
    for row in gaz:
        st.require((row["contacts"] > 0) == (row["outcome"] == "collision") and
                   (row["integration_pass"] or row["outcome"] == "collision"), "Contact or integration mismatch")
        st.require(row["case_path"].endswith("/"+row["layout"]+"+"+row["method"].split("-")[0]),
                   "Flight case mismatch")


def products(record):
    template = (HERE/"Transfer.html.in").read_text(encoding="utf8")
    st.require(template.count("__DATA__") == 1, "Review template marker")
    html = template.replace("__DATA__", st.compact(record).replace("<", "\\u003c"))
    buf = io.StringIO()
    out = csv.writer(buf, lineterminator="\n")
    out.writerow(["track", *FIELDS])
    for label in ("isaac", "gazebo"):
        for row in record[label]:
            out.writerow([label] + [row.get(k) for k in FIELDS])
    return {"Transfer.html": html, "transfer.csv": buf.getvalue()}


def run(args):
    folder = args.output or (args.study/"transfer" if args.study else HERE/"Fixtures")
    if args.study:
        root = args.study.resolve()
        st.require(root.parent == (st.STUDY/"Runs").resolve(), "Expected a simulation run")
        main = render.load(root/"review/Review.html", root)
        record = acquire(root, main)
    else:
        main = render.load(folder/"Review.html")
        record = render.extract(folder/"Transfer.html")
    validate(record, main)
    check = args.check or not args.study
    if not check:
        folder.mkdir(exist_ok=False)
    for name, contents in products(record).items():
        if check:
            st.require((folder/name).read_text(encoding="utf8") == contents, "Changed "+name)
        else:
            with (folder/name).open("x", encoding="utf8", newline="\n") as file:
                file.write(contents)
    print("Verified 9 matched Isaac cases and 9 separate Gazebo flights")
    for method, summary in record["counts"].items():
        print(method, "arrivals", summary["success"], "timeouts", summary["timeout"],
              "collisions", summary["collision"], "protocol passes", summary["integration"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--study", type=Path)
    p.add_argument("--output", type=Path)
    p.add_argument("--check", action="store_true")
    run(p.parse_args())
