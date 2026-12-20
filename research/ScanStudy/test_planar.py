"""Checks for the supplementary CPU-only scan sensitivity experiment."""

import csv
import io
import json
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import planar as p

sys.path.pop(0)


class SyntheticTests(unittest.TestCase):
    def test_source_line_endings_do_not_change_hash(self):
        path = Path("example.py")
        with patch.object(Path, "read_bytes", return_value=b"a\r\nb\r\n"):
            win = p.source.source_digest(path)
            raw = p.source.digest(path)
        with patch.object(Path, "read_bytes", return_value=b"a\nb\n"):
            self.assertEqual(win, p.source.source_digest(path))
            self.assertNotEqual(raw, p.source.digest(path))

    def test_scan_faults_only_change_ranges(self):
        obs = [k / 36 for k in range(36)] + [0.2, 0.7, -0.1, 0.8]
        prev = [0.9] * 40
        self.assertEqual(p.observed("previous_scan", obs, None), obs)
        self.assertEqual(p.observed("previous_scan", obs, prev), prev[:36] + obs[36:])
        self.assertEqual(
            p.observed("yaw_plus_10_deg", obs, prev), [obs[35]] + obs[:35] + obs[36:]
        )
        self.assertEqual(p.observed("known_offset_corrected", obs, prev), obs)
        with self.assertRaises(ValueError):
            p.observed("previous_scan", obs, prev[:-1])

    def test_swept_contact_overrides_arrival(self):
        # Both endpoints are outside the inflated cylinder. The segment crosses it.
        case = {
            "start": (-0.05, 0.499),
            "goal": (0.05, 0.499),
            "obstacles": [(0, 0, 0.3)],
        }
        env = p.Planar(case)
        env.reset(options=case)
        _, _, done, truncated, info = env.step((1.0, 0.0))
        self.assertTrue(done and info["collision"])
        self.assertFalse(truncated or info["success"])
        self.assertAlmostEqual(p.clearance(case, case["start"], case["goal"]), -0.001)

    def test_wall_and_goal(self):
        for x, expected in [(5.7, "collision"), (0, "success")]:
            with self.subTest(x=x):
                case = {"start": (x, 0), "goal": (x + 0.1, 0), "obstacles": []}
                env = p.Planar(case)
                env.reset(options=case)
                self.assertTrue(env.step((1.0, 0.0))[-1][expected])

    def test_timeout_at_240_steps(self):
        row = p.rollout(
            lambda method, obs: (0, 0),
            p.frozen.load_layouts()["open-50000"],
            "APF",
            "ideal",
        )
        self.assertEqual(
            (row["outcome"], row["steps"], row["elapsed_s"]), ("timeout", 240, 24)
        )
        self.assertEqual(row["path_m"], 0)

    def test_recompute_reports_and_verify_matched_routes(self):
        with patch.object(
            Path, "write_bytes", side_effect=AssertionError("Unexpected write")
        ):
            files = p.render()
        self.assertIn(b"<title>", p.viewer(files["json"]))
        self.assertNotIn(b"@@RECORDS@@", p.viewer(files["json"]))
        episodes = json.loads(files["json"])["episodes"]
        records = {(e["method"], e["condition"], e["layout"]): e for e in episodes}
        self.assertEqual(len(records), 48)
        self.assertEqual(
            len(list(csv.DictReader(io.StringIO(files["csv"].decode())))), 48
        )
        for (method, condition, layout), e in records.items():
            self.assertEqual(e["steps"] + 1, len(e["path"]))
            length = sum(math.dist(a, b) for a, b in zip(e["path"], e["path"][1:]))
            self.assertAlmostEqual(e["path_m"], length, places=6)
            self.assertEqual(len(e["guard_indices"]), e["guard_steps"])
            if condition == "known_offset_corrected":
                self.assertEqual(e["path"], records[method, "ideal", layout]["path"])
            if e["outcome"] == "success":
                self.assertLessEqual(e["goal_distance_m"], p.CFG.goal_radius)
            if e["outcome"] == "timeout":
                self.assertEqual(e["steps"], 240)
            if layout.startswith("u_trap-") and method == "PPO":
                self.assertTrue(0 < e["exit_s"] < e["elapsed_s"])
        failures = {
            key
            for key in p.source.LAYOUTS
            if records["PPO", "yaw_plus_10_deg", key]["outcome"] == "timeout"
        }
        self.assertEqual(failures, {"open-50000", "single_obstacle-50001"})


if __name__ == "__main__":
    unittest.main()
