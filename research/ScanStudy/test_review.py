"""Round-trip ROS 2 SQLite and MCAP plus data rejection and geometry tests."""

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_typestore

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import review as r

T = get_typestore(Stores.ROS2_JAZZY)
M = T.types
P = "geometry_msgs/msg/"
START = 100_000_000_000


def config(name="synthetic.db3"):
    return {
        "schema": 1,
        "source": "synthetic",
        "recording_id": "generated_test",
        "file": name,
        "permitted_offline_use": True,
        "permission_reference": "Software test fixture only",
        "scan_topic": "/example/scan",
        "odometry_topic": "/example/odom",
        "scan_frame": "laser",
        "world_frame": "local",
        "body_frame": "body",
        "shared_header_clock_confirmed": True,
        "rigid_mount_and_axes_confirmed": True,
        "planar_window_confirmed": True,
        "goal_in_recording_frame_m": [4.0, 0.0],
        "recording_x_ccw_from_east_deg": 0.0,
        "sensor_xy_in_body_m": [0.0, 0.0],
        "sensor_yaw_in_body_deg": 0.0,
        "horizontal_plane_height_m": 1.9,
        "plane_height_uncertainty_m": 0.02,
        "static_target_bottom_top_m": [0.0, 1.8],
    }


def header(ns, frame):
    stamp = M["builtin_interfaces/msg/Time"](*divmod(ns, 10**9))
    return M["std_msgs/msg/Header"](stamp, frame)


def odom(ns=START, yaw=0.0):
    pt, quat = (
        M[P + "Point"](0.0, 0.0, 1.9),
        M[P + "Quaternion"](0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)),
    )
    vec = M[P + "Vector3"]
    pose = M[P + "PoseWithCovariance"](M[P + "Pose"](pt, quat), np.zeros(36))
    twist = M[P + "TwistWithCovariance"](
        M[P + "Twist"](vec(0.3, 0.0, 0.0), vec(0.0, 0.0, 0.0)), np.zeros(36)
    )
    return M[r.ODOM](header(ns, "local"), "body", pose, twist)


def scan(ns=START):
    ranges = np.full(720, 8.0, dtype=np.float32)
    ranges[360] = 1.2
    step = math.tau / 720
    return M[r.SCAN](
        header(ns, "laser"),
        -math.pi,
        math.pi - step,
        step,
        0.00005,
        0.1,
        0.05,
        12.0,
        ranges,
        np.zeros(0, dtype=np.float32),
    )


def fixture(path, mcap=False, *, all_invalid=False, reset=False):
    fmt = StoragePlugin.MCAP if mcap else StoragePlugin.SQLITE3
    with Writer(path, version=9, storage_plugin=fmt) as w:
        sc = w.add_connection("/example/scan", r.SCAN, typestore=T)
        od = w.add_connection("/example/odom", r.ODOM, typestore=T)
        for i, ms in enumerate((0, 100, 200, 300, 400, 600, 700, 800)):
            ns = START + ms * 10**6
            om = odom(ns - 10_000_000)
            sm = scan(START if reset and i == 7 else ns)
            if i == 1:
                sm.ranges[330:390] = np.inf
            if i == 2:
                sm.ranges[8] = np.nan
            if i == 3:
                sm.header.frame_id = "different_mount"
            if all_invalid:
                sm.ranges[:] = np.inf
            if i != 4:
                w.write(od, ns - 10**6, T.serialize_cdr(om, r.ODOM))
            w.write(sc, ns, T.serialize_cdr(sm, r.SCAN))
    return next(path.glob("*.mcap" if mcap else "*.db3"))


class Tests(unittest.TestCase):
    def test_formats_and_immutability(self):
        for mcap in [False, True]:
            with self.subTest(mcap=mcap), tempfile.TemporaryDirectory() as tmp:
                f = Path(tmp)
                p = fixture(f / "sample", mcap)
                init = r.digest(p)
                cfg = f / "cfg.json"
                cfg.write_text(json.dumps(config(str(p))))
                self.assertEqual(sorted(k["count"] for k in r.inspect(p)), [7, 8])
                result = r.run(cfg, f / "report")
                self.assertEqual(
                    (result["scan_count"], result["paired_states"]), (8, 4)
                )
                self.assertEqual(
                    result["first_exclusion_counts"],
                    {
                        "unobserved_sector": 1,
                        "invalid_beam": 1,
                        "scan_frame": 1,
                        "stale_pose": 1,
                    },
                )
                self.assertEqual(result["gaps_over_150ms"], 1)
                self.assertEqual(result["vertical_screen"], "above_target")
                self.assertEqual(init, r.digest(p))
                self.assertEqual(
                    len((f / "report/frames.csv").read_text().splitlines()), 9
                )
                with self.assertRaises(FileExistsError):
                    r.run(cfg, f / "report")

    def test_preserve_unowned_output_on_exclusive_open_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            cfg = folder / "cfg.json"
            cfg.write_text(json.dumps(config()), encoding="utf-8")
            out = folder / "report"
            original = Path.open

            def concurrent_open(path, *args, **kwargs):
                if path == out / "review.json" and args[0] == "x":
                    with original(path, "x", encoding="utf-8") as other:
                        other.write("preserve this file")
                return original(path, *args, **kwargs)

            with (
                patch.object(r, "analyse", return_value=({}, [{"index": 1}])),
                patch.object(Path, "open", concurrent_open),
                self.assertRaises(FileExistsError),
            ):
                r.run(cfg, out)
            self.assertFalse((out / "frames.csv").exists())
            self.assertEqual((out / "review.json").read_text(), "preserve this file")

    def test_coordinate_chain(self):
        c = config()
        c.update(recording_x_ccw_from_east_deg=90, sensor_yaw_in_body_deg=-90)
        o = r.observation(scan(), odom(yaw=math.pi / 2), c, {})
        self.assertEqual(len(o), 40)
        self.assertAlmostEqual(o[9], 0.2)
        self.assertAlmostEqual(o[36], 0.0)
        self.assertAlmostEqual(o[37], 4 / 12)
        self.assertAlmostEqual(o[38], -0.3)
        self.assertAlmostEqual(o[39], 0.0)

    def test_offset_and_saturation(self):
        c = config()
        c["sensor_xy_in_body_m"] = [0.3, 0.0]
        o = r.observation(scan(), odom(), c, {})
        self.assertAlmostEqual(o[0], 0.25)
        self.assertEqual(o[18], 1.0)

    def test_unknown_geometry(self):
        c = config()
        c["horizontal_plane_height_m"] = None
        self.assertEqual(r.visibility(c), "unknown")
        c["horizontal_plane_height_m"] = 1.8
        self.assertEqual(r.visibility(c), "possible_overlap_only")

    def test_no_unconfirmed_sources(self):
        for option in (
            "permitted_offline_use",
            "planar_window_confirmed",
            "shared_header_clock_confirmed",
            "rigid_mount_and_axes_confirmed",
            "permission_reference",
            "sensor_xy_in_body_m",
            "recording_x_ccw_from_east_deg",
        ):
            with self.subTest(option=option), self.assertRaises(ValueError):
                r.validate({**config(), option: None})

    def test_metadata_consistency(self):
        for changes in (
            {"schema": True},
            {"recording_id": 1},
            {"scan_frame": "local"},
            {"scan_frame": "body", "sensor_xy_in_body_m": [0.5, 0]},
            {"scan_frame": "body", "sensor_yaw_in_body_deg": 15},
            {"scan_frame": " laser"},
            {"odometry_topic": " /example/odom"},
            {"horizontal_plane_height_m": -1, "plane_height_uncertainty_m": None},
            {"horizontal_plane_height_m": None, "static_target_bottom_top_m": [2, 1]},
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                r.validate({**config(), **changes})
        r.validate({**config(), "scan_frame": "body"})

    def test_pose_rejections(self):
        m = odom()
        m.pose.pose.orientation.x = 1.0
        with self.assertRaisesRegex(ValueError, "invalid_quaternion"):
            r.pose(m, config())
        m.pose.pose.orientation.w = 0.0
        with self.assertRaisesRegex(ValueError, "tilted_pose"):
            r.pose(m, config())
        with self.assertRaisesRegex(ValueError, "odometry_frame"):
            r.pose(odom(), {**config(), "world_frame": "unknown"})

    def test_scan_geometry(self):
        for attr, val, reason in (
            ("range_max", 5.0, "insufficient_sensor_range"),
            ("range_min", 6.0, "insufficient_sensor_range"),
            ("angle_max", 0.0, "angle_count_mismatch"),
            ("time_increment", 0.0, "unknown_sweep_time"),
            ("time_increment", 0.001, "long_sweep"),
        ):
            m = scan()
            setattr(m, attr, val)
            with self.assertRaisesRegex(ValueError, reason):
                r.observation(m, odom(), config(), {})
        m = scan()
        m.ranges = m.ranges[:360]
        m.angle_max = m.angle_min + m.angle_increment * 359
        with self.assertRaisesRegex(ValueError, "partial_or_repeated_fov"):
            r.observation(m, odom(), config(), {})

    def test_no_usable_pairs(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = fixture(Path(tmp) / "bad", all_invalid=True)
            result, rows = r.analyse(config(), path)
            self.assertIsNone(result["mean_raw_ppo_apf_l2"])
            self.assertEqual(result["decision"], "no_eligible_pairs")
            self.assertTrue(all(x["exclusion"] for x in rows))

    def test_clock_reset(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = fixture(Path(tmp) / "reset", reset=True)
            with self.assertRaisesRegex(ValueError, "Non-increasing scan"):
                r.analyse(config(), path)

    def test_wrong_topic(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = fixture(Path(tmp) / "source")
            with self.assertRaisesRegex(ValueError, "scan_topic"):
                r.analyse({**config(), "scan_topic": "/unavailable"}, path)


if __name__ == "__main__":
    unittest.main()
