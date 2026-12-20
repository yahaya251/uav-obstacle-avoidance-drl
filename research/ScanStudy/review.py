"""Offline inspection of a local ROS 2 recording. No discovery, publishing or vehicle interface."""

import argparse
import csv
import hashlib
import json
import math
import re
import statistics
import sys
from collections import Counter, deque
from pathlib import Path

from rosbags.rosbag2 import Reader, ReaderError
from rosbags.serde import SerdeError
from rosbags.typesys import Stores, get_typestore

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
try:
    import inputs
finally:
    sys.path.pop(0)

SCAN, ODOM = "sensor_msgs/msg/LaserScan", "nav_msgs/msg/Odometry"
# Analysis exclusions only. No hardware operating limits or clearance claims.
SKEW_NS, SPAN_NS, INTERVAL_NS = 50_000_000, 100_000_000, 150_000_000
TILT_DEG = 2.0
SOURCE = ("synthetic", "simulation", "uav_recording", "ugv_proxy")
TAU = math.tau


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def finite(*values):
    return all(type(x) in (int, float) and math.isfinite(x) for x in values)


def pair(values):
    return isinstance(values, list) and len(values) == 2 and finite(*values)


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def local_file(path):
    p = Path(path)
    need(not str(p).startswith(("\\\\", "//")), "Use a local recording.")
    p = p.resolve(strict=True)
    need(not str(p).startswith(("\\\\", "//")), "Use a local recording.")
    need(
        p.is_file() and p.suffix.lower() in (".db3", ".mcap"),
        "Select one self-contained ROS 2 .db3 or .mcap file.",
    )
    return p


def validate(c):
    need(
        isinstance(c, dict)
        and type(c.get("schema")) is int
        and c["schema"] == 1
        and c.get("source") in SOURCE,
        "Confirm the recording source.",
    )
    need(
        isinstance(c.get("recording_id"), str)
        and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", c.get("recording_id", "")),
        "Use an anonymous recording ID.",
    )
    need(
        c.get("permitted_offline_use") is True
        and isinstance(c.get("permission_reference"), str)
        and c["permission_reference"].strip(),
        "Document permission for local analysis.",
    )
    for k in (
        "scan_topic",
        "odometry_topic",
        "scan_frame",
        "body_frame",
        "world_frame",
    ):
        need(
            isinstance(c.get(k), str) and c[k] and c[k].strip() == c[k],
            "Missing or padded " + k,
        )
    need(
        c["scan_topic"] != c["odometry_topic"]
        and c["world_frame"] not in (c["body_frame"], c["scan_frame"]),
        "Check topic names and parent/child frames.",
    )
    for k in (
        "shared_header_clock_confirmed",
        "rigid_mount_and_axes_confirmed",
        "planar_window_confirmed",
    ):
        need(c.get(k) is True, "Unconfirmed assumption: " + k)
    for k in ("goal_in_recording_frame_m", "sensor_xy_in_body_m"):
        need(pair(c.get(k)), "Expected a finite metric pair: " + k)
    for k in ("recording_x_ccw_from_east_deg", "sensor_yaw_in_body_deg"):
        need(finite(c.get(k)) and abs(c[k]) <= 360, "Check the measured angle: " + k)
    if c["scan_frame"] == c["body_frame"]:
        need(
            c["sensor_xy_in_body_m"] == [0, 0]
            and c["sensor_yaw_in_body_deg"] % 360 == 0,
            "Identical scan and body frames require an identity transform.",
        )
    visibility(c)


def visibility(c):
    h, err, obj = (
        c.get(k)
        for k in (
            "horizontal_plane_height_m",
            "plane_height_uncertainty_m",
            "static_target_bottom_top_m",
        )
    )
    need(
        all(v is None or (finite(v) and v >= 0) for v in (h, err))
        and (obj is None or (pair(obj) and 0 <= obj[0] < obj[1])),
        "Invalid height bounds.",
    )
    if h is None or err is None or obj is None:
        return "unknown"
    if h - err > obj[1]:
        return "above_target"
    if h + err < obj[0]:
        return "below_target"
    return "possible_overlap_only"


def inspect(path):
    with Reader(local_file(path)) as reader:
        return [
            {
                "topic": c.topic,
                "type": c.msgtype,
                "count": c.msgcount,
                "supported_type": c.msgtype in (SCAN, ODOM),
            }
            for c in reader.connections
        ]


def rotate(x, y, a):
    co, si = math.cos(a), math.sin(a)
    return co * x - si * y, si * x + co * y


def stamp(msg):
    t = msg.header.stamp
    need(0 <= t.nanosec < 1_000_000_000 and t.sec >= 0, "invalid_timestamp")
    return t.sec * 1_000_000_000 + t.nanosec


def pose(msg, c):
    need(
        msg.header.frame_id == c["world_frame"]
        and msg.child_frame_id == c["body_frame"],
        "odometry_frame",
    )
    p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
    need(finite(q.x, q.y, q.z, q.w, p.x, p.y, p.z, v.x, v.y, v.z), "nonfinite_odometry")
    norm = math.hypot(q.x, q.y, q.z, q.w)
    need(abs(norm - 1.0) < 0.001, "invalid_quaternion")
    x, y, z, w = (a / norm for a in (q.x, q.y, q.z, q.w))
    need(1 - 2 * (x * x + y * y) >= math.cos(math.radians(TILT_DEG)), "tilted_pose")
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    world = math.radians(c["recording_x_ccw_from_east_deg"])
    gx, gy = c["goal_in_recording_frame_m"]
    de, dn = rotate(gx - p.x, gy - p.y, world)
    need(max(abs(de), abs(dn)) <= 12.0, "goal_outside_input_scale")
    # Odometry twist is expressed in the child frame, not in the parent frame.
    ve, vn = rotate(v.x, v.y, world + yaw)
    return world + yaw, [de / 12.0, dn / 12.0, ve, vn]


def observation(scan, odom, c, row):
    need(scan.header.frame_id == c["scan_frame"], "scan_frame")
    yaw, tail = pose(odom, c)
    n = len(scan.ranges)
    a0, da, end = scan.angle_min, scan.angle_increment, scan.angle_max
    dt, lo, hi = scan.time_increment, scan.range_min, scan.range_max
    need(
        36 <= n <= 100_000
        and finite(a0, da, end, dt, lo, hi)
        and da != 0
        and 0 <= lo < hi
        and dt >= 0,
        "invalid_scan_geometry",
    )
    need(dt > 0 or c.get("instantaneous_scan_confirmed") is True, "unknown_sweep_time")
    need(
        abs(end - a0 - (n - 1) * da) <= max(1e-5, abs(da) * 0.01),
        "angle_count_mismatch",
    )
    span_ns = round((n - 1) * dt * 1e9)
    row["span_ms"] = span_ns / 1e6
    need(span_ns <= SPAN_NS, "long_sweep")
    need(
        abs((n - 1) * da) <= TAU + 0.0001 and n * abs(da) >= TAU - 0.0001,
        "partial_or_repeated_fov",
    )
    need(lo < 6.0 <= hi, "insufficient_sensor_range")
    sx, sy = rotate(*c["sensor_xy_in_body_m"], yaw)
    offset = yaw + math.radians(c["sensor_yaw_in_body_deg"])
    minima = [math.inf] * 36
    invalid = 0
    for i, radius in enumerate(scan.ranges):
        r = float(radius)
        if not math.isfinite(r) or not (lo <= r <= hi) or r <= 0:
            invalid += 1
            continue
        a = a0 + i * da + offset
        x, y = sx + r * math.cos(a), sy + r * math.sin(a)
        j = math.floor((math.atan2(y, x) + math.pi / 36) * 36 / TAU) % 36
        minima[j] = min(minima[j], math.hypot(x, y))
    row.update(valid_sectors=sum(map(math.isfinite, minima)), invalid_beams=invalid)
    need(row["valid_sectors"] == 36, "unobserved_sector")
    # The conservative pilot does not infer free space, even for a partial invalid fan.
    need(invalid == 0, "invalid_beam")
    return [min(m, 6.0) / 6.0 for m in minima] + tail


def statistics_ms(values):
    if not values:
        return None
    data = sorted(values)
    return {
        "n": len(data),
        "median": statistics.median(data),
        "p95": data[math.ceil(0.95 * len(data)) - 1],
        "max": data[-1],
    }


def analyse(c, path):
    """One pass in recorded order. No look-ahead or interpolation of future poses."""
    validate(c)
    path = local_file(path)
    start_digest = digest(path)
    types = get_typestore(Stores.ROS2_JAZZY)
    action = inputs.load_policy()
    odometry = deque(maxlen=1024)
    rows, intervals, skews, differences = [], [], [], []
    reasons = Counter()
    previous_scan = previous_pose = None
    poses = 0
    with Reader(path) as reader:
        channels = []
        for key, kind in (("scan_topic", SCAN), ("odometry_topic", ODOM)):
            match = [v for v in reader.connections if v.topic == c[key]]
            need(
                len(match) == 1
                and match[0].msgtype == kind
                and match[0].ext.serialization_format == "cdr",
                "Expected one CDR channel for " + key,
            )
            channels.extend(match)
        for channel, _, wire in reader.messages(connections=channels):
            msg = types.deserialize_cdr(wire, channel.msgtype)
            ns = stamp(msg)
            if channel.msgtype == ODOM:
                poses += 1
                need(
                    previous_pose is None or ns > previous_pose,
                    "Non-increasing odometry time. Split the session.",
                )
                previous_pose = ns
                odometry.append((ns, msg))
                continue
            row = {
                "index": len(rows) + 1,
                "header_ns": ns,
                "beams": len(msg.ranges),
                "gap_ms": None,
                "skew_ms": None,
                "span_ms": None,
                "invalid_beams": None,
                "valid_sectors": None,
                "exclusion": "",
                "raw_difference_l2": None,
            }
            rows.append(row)
            if previous_scan is not None:
                delta = ns - previous_scan
                need(delta > 0, "Non-increasing scan time. Split the session.")
                row["gap_ms"] = delta / 1e6
                intervals.append(delta / 1e6)
            previous_scan = ns
            try:
                pair_msg = next((p for p in reversed(odometry) if p[0] <= ns), None)
                need(pair_msg is not None, "no_prior_pose")
                delay = ns - pair_msg[0]
                row["skew_ms"] = delay / 1e6
                skews.append(delay / 1e6)
                need(delay <= SKEW_NS, "stale_pose")
                obs = observation(msg, pair_msg[1], c, row)
            except ValueError as error:
                row["exclusion"] = str(error)
                reasons[str(error)] += 1
                continue
            gap = math.dist(action("PPO", obs), action("APF", obs))
            need(math.isfinite(gap), "Unexpected policy output.")
            differences.append(gap)
            row["raw_difference_l2"] = round(gap, 9)
    need(poses and rows, "Incomplete recording. Both channels must contain messages.")
    need(digest(path) == start_digest, "Recording changed during analysis.")
    vertical = visibility(c)
    return {
        "recording_id": c["recording_id"],
        "source": c["source"],
        "scope": "offline_only",
        "recording_sha256": start_digest,
        "actor_sha256": digest(inputs.FIXTURES / "actor_v2.json"),
        "actor_source": "study01",
        "seed": 27,
        "review_code_sha256": inputs.source_digest(Path(__file__)),
        "source_sha256_lf": {
            name: inputs.source_digest(inputs.REPO / name)
            for name in (
                "research/ScanStudy/inputs.py",
                "research/FlightStudy/Sim/controller.py",
                "research/CrossSim/Policy/frozen.py",
            )
        },
        "analysis_parameters": {
            "max_pose_skew_ms": SKEW_NS / 1e6,
            "max_sweep_ms": SPAN_NS / 1e6,
            "max_body_tilt_deg": TILT_DEG,
            "long_interval_ms": INTERVAL_NS / 1e6,
        },
        "scan_count": len(rows),
        "odom_count": poses,
        "paired_states": len(differences),
        "excluded_scans": len(rows) - len(differences),
        "first_exclusion_counts": dict(reasons),
        "scan_interval_ms": statistics_ms(intervals),
        "prior_pose_skew_ms": statistics_ms(skews),
        "gaps_over_150ms": sum(dt > INTERVAL_NS / 1e6 for dt in intervals),
        "vertical_screen": vertical,
        "target_detection": "unverified",
        "mean_raw_ppo_apf_l2": statistics.fmean(differences) if differences else None,
        "decision": "review_paired_states" if differences else "no_eligible_pairs",
        "limits": [
            "No flight, commands, clearance certification or physical success estimate.",
            "Screen the target height separately. Overlap does not establish a detection.",
            "Header skew is not sensor-to-actuator latency. No motion deskew is applied.",
            "Only selected samples are analysed. UGV sensor records remain a ground proxy.",
            "Output differences are dimensionless and are not avoidance scores.",
        ],
    }, rows


def run(config_path, out):
    config_path = Path(config_path).resolve(strict=True)
    original = config_path.read_bytes()
    c = json.loads(original.decode("utf-8-sig"))
    need(isinstance(c, dict), "Expected an object.")
    need(
        isinstance(c.get("file"), str) and c["file"].strip(),
        "Specify a local bag file.",
    )
    validate(c)
    result, rows = analyse(c, config_path.parent / c["file"])
    result["config_sha256"] = hashlib.sha256(original).hexdigest()
    need(
        result["config_sha256"] == digest(config_path),
        "Configuration changed during analysis.",
    )
    dest = Path(out)
    dest.mkdir(parents=True, exist_ok=False)
    created = []
    try:
        with (dest / "frames.csv").open("x", newline="", encoding="utf-8") as stream:
            created.append(dest / "frames.csv")
            writer = csv.DictWriter(stream, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        with (dest / "review.json").open("x", encoding="utf-8") as stream:
            created.append(dest / "review.json")
            json.dump(result, stream, indent=2, allow_nan=False)
            stream.write("\n")
    except BaseException:
        for path in created:
            path.unlink(missing_ok=True)
        # A different writer may own a file that blocked exclusive creation.
        if not any(dest.iterdir()):
            dest.rmdir()
        raise
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="task", required=True)
    inv = sub.add_parser(
        "inventory", help="Read topic metadata from an authorized local recording."
    )
    inv.add_argument("file", type=Path)
    trial = sub.add_parser(
        "review", help="Compare APF and PPO on a previously recorded segment."
    )
    trial.add_argument("config", type=Path)
    trial.add_argument(
        "--out", type=Path, required=True, help="New result folder. Never overwrites."
    )
    args = parser.parse_args()
    if args.task == "inventory":
        print(json.dumps(inspect(args.file), indent=2))
        return 0
    result = run(args.config, args.out)
    print(json.dumps(result, indent=2))
    return 0 if result["paired_states"] else 2


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, RuntimeError, ReaderError, SerdeError) as exc:
        print(f"Review stopped: {exc}", file=sys.stderr)
        sys.exit(1)
