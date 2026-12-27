"""Produce one offline review page, or validate a shipped one without opening a browser."""

import argparse
import csv
from hashlib import sha256
import io
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def html(data, air):
    template = (HERE / "Review.html.in").read_text(encoding="utf-8")
    if template.count("__DATA__") != 1 or template.count("__AIR__") != 1:
        raise ValueError("Unexpected template fields")
    def encode(obj):
        return json.dumps(obj, allow_nan=False, ensure_ascii=True, separators=(",", ":")).replace("<", "\\u003c")
    if "replication" in data:
        example = json.loads((HERE/"Fixtures/flag_example.json").read_bytes())
        cases = data["gazebo"]["cases"]
        if any(r["log_sha256"] == example["log_sha256"] for r in cases):
            import flag_example
            case, = (r for r in cases if r["log_sha256"] == example["log_sha256"])
            flag_example.verify(example, case)
            insert = (HERE/"Flag.html.in").read_text(encoding="utf8")
            where = '<section class="card"><div class="row"><h2>All recorded outcomes'
            if template.count(where) != 1 or insert.count("__EXAMPLE__") != 1:
                raise ValueError("Missing flag experiment marker")
            template = template.replace(where, insert.replace("__EXAMPLE__", encode(example))+where)
    return template.replace("__DATA__", encode(data)).replace("__AIR__", encode(air))


def extract(file):
    page = file.read_text(encoding="utf-8")
    records = [r for r in page.splitlines() if r.startswith("const D=") and r.endswith(";")]
    if len(records) != 1:
        raise ValueError("Missing review data")
    return json.loads(records[0][len("const D="):-1])


def exit_times(row):
    return [round(row[k], 4) if row[k] is not None else None for k in ("exit_s", "post_exit_s")]


def csv_text(data):
    text = io.StringIO()
    writer = csv.writer(text, lineterminator="\n")
    writer.writerow(["track", "split", "layout", "controller", "outcome", "navigation_s", "path_m",
                     "goal_distance_m", "min_clearance_m", "guard_steps", "integration", "decision_count",
                     "retreat_steps", "missing_sectors", "capped_returns", "exit_s", "post_exit_s"])
    for track, samples in (("Isaac Lab", data["isaac"]["cases"]), ("Gazebo", data["gazebo"]["cases"])):
        for r in samples:
            timing = r["nav_s"] if "nav_s" in r else r["steps"] / 10
            writer.writerow([track, r.get("split", "paired"), r["layout"], r["method"], r["outcome"],
                             round(timing, 4), round(r["path_m"], 5), round(r["goal_m"], 5),
                             round(r["min_clearance_m"], 5), r["guard_steps"], r.get("integration_pass", ""),
                             r.get("decision_count", ""), r["retreat_steps"], r["missing_sectors"], r["capped_returns"], *exit_times(r)])
    return text.getvalue()


def verify_pair(first, repeat, study):
    """Use two disjoint sets of ULogs and identical Isaac observations and policies."""
    from study import verify
    verify(first, study)
    verify(repeat, study)
    for name in ("schema", "frames", "platform_sha256", "layouts", "selection"):
        if first[name] != repeat[name]:
            raise ValueError("Different " + name)
    if set(first["runs"].values()) & set(repeat["runs"].values()):
        raise ValueError("The studies must have independent acquisition paths")
    for name in ("cases", "paired", "paths_mm", "other_layouts", "counts", "stage", "cpu_max_error_m", "cuda_device"):
        if first["isaac"][name] != repeat["isaac"][name]:
            raise ValueError("Isaac records differ. Keep both studies in separate reviews.")
    if first["isaac"]["raw_sha256"]["layouts.json"] != repeat["isaac"]["raw_sha256"]["layouts.json"]:
        raise ValueError("Different layouts")
    rows = first["gazebo"]["cases"] + repeat["gazebo"]["cases"]
    if len({item["log_sha256"] for item in rows}) != 36:
        raise ValueError("An entry does not have a distinct ULog")
    for key in ("observer", "pace", "stack", "firmware", "platform_sha256", "lidar_binary_sha256"):
        if any(item[key] != rows[0][key] for item in rows):
            raise ValueError("Different Gazebo component " + key)


def combine(first, repeat, study):
    verify_pair(first, repeat, study)
    return {**first, "replication": {
        "runs": repeat["runs"], "isaac_raw_sha256": repeat["isaac"]["raw_sha256"],
        "gazebo": repeat["gazebo"]}}


def unpack(first):
    pair = first["replication"]
    return {**{k: v for k, v in first.items() if k != "replication"},
            "runs": pair["runs"], "gazebo": pair["gazebo"],
            "isaac": {**first["isaac"], "raw_sha256": pair["isaac_raw_sha256"]}}


def replication_text(review):
    repeat = review["replication"]
    stream = io.StringIO()
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(["run", "track", "layout", "controller", "outcome", "navigation_s", "path_m",
                     "goal_distance_m", "min_clearance_m", "guard_steps", "integration", "decision_count",
                     "missing_sectors", "cloud_samples", "max_cloud_age_s", "log_sha256", "retreat_steps", "capped_returns", "exit_s", "post_exit_s"])
    for r in repeat["gazebo"]["cases"]:
        run = repeat["runs"]["current" if r["method"] == "PPO" else "frozen"]
        writer.writerow([run, "Gazebo", r["layout"], r["method"], r["outcome"], round(r["nav_s"], 4),
                         round(r["path_m"], 5), round(r["goal_m"], 5), round(r["min_clearance_m"], 5),
                         r["guard_steps"], r["integration_pass"], r["decision_count"], r["missing_sectors"],
                         r["cloud_samples"], round(r["max_cloud_age_s"], 4), r["log_sha256"],
                         r["retreat_steps"], r["capped_returns"], *exit_times(r)])
    return stream.getvalue()


def load(page, study=None):
    from study import verify
    import platform_model as pm
    result = extract(page)
    if "replication" in result:
        verify_pair(result, unpack(result), study or HERE / "Fixtures")
    else:
        verify(result, study or HERE / "Fixtures")
    if html(result, pm.AIR) != page.read_text(encoding="utf8"):
        raise ValueError("Page no longer matches the current viewer")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, help="Private result of study.py")
    parser.add_argument("--repeat", type=Path, help="Independent study.py output with matching Isaac results")
    parser.add_argument("--output", type=Path, default=HERE / "Fixtures")
    parser.add_argument("--study", type=Path, default=HERE / "Fixtures")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    target = args.output / "Review.html"
    table = args.output / "outcomes.csv"
    paired = args.output / "replication.csv"
    if args.repeat and not args.data:
        parser.error("--repeat also requires --data")
    if args.check:
        result = load(target, args.study.resolve())
        if csv_text(result) != table.read_text(encoding="ascii"):
            raise ValueError("CSV does not match the record")
        if "replication" in result:
            if replication_text(result) != paired.read_text(encoding="ascii"):
                raise ValueError("Replication table does not match the review")
        elif paired.exists():
            raise ValueError("Unexpected replication table")
        if args.data:
            original = json.loads(args.data.read_bytes())
            if args.repeat:
                original = combine(original, json.loads(args.repeat.read_bytes()), args.study.resolve())
            if original != result:
                raise ValueError("Recorded results no longer match the review")
        size = "36 Gazebo flights and two matched sets of 318" if "replication" in result else "18 Gazebo flights and 318"
        print(f"Verified Qingyun-2 review with {size} Isaac Lab episodes. No new simulation.")
        return
    if not args.data or target.exists() or table.exists() or paired.exists():
        parser.error("Choose a new output directory and supply --data, or use --check")
    from study import verify
    import platform_model as pm
    result = json.loads(args.data.read_bytes())
    verify(result, args.study.resolve())
    if args.repeat:
        result = combine(result, json.loads(args.repeat.read_bytes()), args.study.resolve())
    args.output.mkdir(exist_ok=True, parents=True)
    target.write_text(html(result, pm.AIR), encoding="utf-8", newline="\n")
    table.write_text(csv_text(result), encoding="ascii", newline="\n")
    if args.repeat:
        paired.write_text(replication_text(result), encoding="ascii", newline="\n")
    print("Wrote", target, sha256(target.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
