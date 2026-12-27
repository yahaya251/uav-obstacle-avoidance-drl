"""Account for attempts that ended before navigation and their *single* repeats."""
import argparse
import json
import re
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import study as st
import render


def sources(page, extra):
    for campaign in [page] + ([page["replication"]] if "replication" in page else []):
        for row in campaign["gazebo"]["cases"]:
            yield campaign["runs"]["current" if row["method"] == "PPO" else "frozen"], row
    if extra:
        for row in extra["gazebo"]:
            yield extra["run"] + ("-prior" if row["method"] != "PPO" else "") + "/regression", row


def retry_rows(page, extra):
    rows = {}
    for batch, row in sources(page, extra):
        key = row["layout"] + "+" + row["method"].split("-")[0]
        parts = row["case_path"].split("/")
        st.require(len(parts) == 2 and parts[1] == key, "Bad case path")
        if parts[0] != batch.split("/")[1]:
            st.require(re.fullmatch(r"startup-[0-9]{8}-[0-9]{6}-[a-f0-9]{5}", parts[0]), "Unexpected retry folder")
            rows[batch+"/"+key] = row
    return rows


def audit_raw(page, extra):
    from review_batch import aborted_start, failed_attach
    import read_power
    base = (st.STUDY/"Runs").resolve()
    rows = []
    for attempt, trace in retry_rows(page, extra).items():
        path = (base/attempt).resolve()
        st.require(path.is_relative_to(base), "Outside local runs")
        run = path.parents[1]
        selected = run/trace["case_path"]
        st.require(selected in st.collect(run, path.parent), "Unmatched startup retry")
        status = st.read(path/"status.json")
        st.require(status["name"] == path.name and not status["accepted"], "Expected an aborted start")
        c = path/"capture"
        data = dict(attempt=attempt, retry=trace["case_path"], retry_ulog=trace["log_sha256"], decisions=0,
                    session_sha256=st.sha(c/"session.json"), trace_sha256=st.sha(c/"trace.csv"))
        if status["simulation"] == status["power"] == 0 and aborted_start(path):
            events = [json.loads(line) for line in (c/"events.jsonl").read_bytes().splitlines()]
            fault = next(event for event in events if event["event"] == "invalid_power")
            power = st.read(c/"power.json")
            ulog = c/power["ulog"]
            st.require(ulog.parent == c and ulog.suffix == ".ulg" and read_power.read_ulg(ulog) == power,
                       "Power log mismatch")
            data.update(cause="battery telemetry", abort_ulog=power["sha256"], landed_disarmed=True,
                        age_s=fault["age"], gap_s=power["longest_gap_s"], voltage_v=power["voltage_v"],
                        unhealthy_frames=len(power["battery_health_flag_s"]), warning=power["warning"],
                        faults=power["faults"], failsafe_frames=power["status_failsafe"])
        elif status["simulation"] and status["power"] and failed_attach(path):
            data.update(cause="model attachment", armed=False)
        else:
            raise ValueError("No evidence for pre-navigation exclusion")
        rows.append(data)
    return rows


def verify(rows, page, extra):
    expected = retry_rows(page, extra)
    used = {r["log_sha256"] for _, r in sources(page, extra)}
    st.require(len(rows) == len(expected) and {x["attempt"] for x in rows} == set(expected), "Retry count")
    seen = set()
    for row in rows:
        trial = expected[row["attempt"]]
        pair = (row["attempt"].rsplit("/", 1)[0], row["cause"])
        st.require(pair not in seen and row["decisions"] == 0 and row["retry"] == trial["case_path"]
                   and row["retry_ulog"] == trial["log_sha256"], "Unexpected startup ledger entry")
        seen.add(pair)
        for k in ("session_sha256", "trace_sha256", "retry_ulog"):
            st.require(re.fullmatch(r"[a-f0-9]{64}", row[k]), "Bad evidence digest")
        if row["cause"] == "battery telemetry":
            st.require(row["landed_disarmed"] and row["abort_ulog"] not in used
                       and re.fullmatch(r"[a-f0-9]{64}", row["abort_ulog"])
                       and min(row["age_s"], row["gap_s"], row["unhealthy_frames"], row["failsafe_frames"]) >= 0,
                       "Unverified telemetry abort")
            used.add(row["abort_ulog"])
        else:
            st.require(row["cause"] == "model attachment" and row["armed"] is False, "Other failure")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, default=HERE/"Fixtures")
    parser.add_argument("--raw", action="store_true", help="Use original captures on this machine")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    primary = render.load(args.folder/"Review.html")
    transfer = args.folder/"Transfer.html"
    extra = render.extract(transfer) if transfer.exists() else None
    if extra:
        import regression
        regression.validate(extra, primary)
    target = args.folder/"starts.json"
    items = audit_raw(primary, extra) if args.raw else st.read(target)
    verify(items, primary, extra)
    if args.check or not args.raw:
        st.require(st.read(target) == items, "Pre-navigation ledger mismatch")
    else:
        with target.open("x", encoding="ascii", newline="\n") as file:
            json.dump(items, file, indent=2, allow_nan=False)
            file.write("\n")
    print("Verified pre-navigation records", len(items), "from", "original captures" if args.raw else "released summaries")
