"""Pure scalar tests and negative controls for the independent escape audit."""
import hashlib
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import escape_check as check


class EscapeTests(unittest.TestCase):
    def setUp(self):
        self.layout = {"family": "open", "start": (0., 0.), "goal": (.4, 0.), "obstacles": []}
        self.path = [(0., 0.), (.01, 0.), (.03, 0.), (.06, 0.)]
        self.row = {"steps": 3, "success": True, "collision": False, "timeout": False,
                    "guard_stop_steps": 0, "path_length_m": .06, "min_clearance_m": 5.74,
                    "goal_distance_m": .34, "episode_return": 1., "exit_step": None}

    def test_arrival(self):
        self.assertEqual(check.verify_trace(self.row, self.path, self.layout), 0)

    def test_reject_teleport(self):
        self.path[1] = (1., 0.)
        with self.assertRaisesRegex(ValueError, "speed"):
            check.verify_trace(self.row, self.path, self.layout)

    def test_acceleration_limit(self):
        self.path[1] = (.05, 0.)
        with self.assertRaisesRegex(ValueError, "Acceleration"):
            check.verify_trace(self.row, self.path, self.layout)

    def test_first_goal_crossing(self):
        self.layout["goal"] = (.37, 0.)
        with self.assertRaisesRegex(ValueError, "terminal state"):
            check.verify_trace(self.row, self.path, self.layout)

    def test_corrupted_distances(self):
        for k in ("goal_distance_m", "min_clearance_m", "path_length_m"):
            with self.subTest(field=k), self.assertRaisesRegex(ValueError, "distance mismatch"):
                check.verify_trace({**self.row, k: self.row[k] + .01}, self.path, self.layout)

    def test_nonfinite_coordinates(self):
        self.path[2] = (math.nan, 0.)
        with self.assertRaisesRegex(ValueError, "coordinate"):
            check.verify_trace(self.row, self.path, self.layout)

    def test_impossible_stop(self):
        self.row["guard_stop_steps"] = 1
        with self.assertRaisesRegex(ValueError, "Range-stop"):
            check.verify_trace(self.row, self.path, self.layout)

    def test_guard_before_transition(self):
        # The first pre-action range is .556, the second .546. The first step
        # is free and each of the remaining 239 must be a zero-velocity stop.
        self.layout["obstacles"] = [(.856, 0., .30)]
        self.layout["goal"] = (2., 0.)
        self.row.update(steps=240, timeout=True, success=False, guard_stop_steps=239,
                        goal_distance_m=1.99, path_length_m=.01, min_clearance_m=.346)
        path = [(0., 0.)] + [(.01, 0.)]*240
        self.assertEqual(check.verify_trace(self.row, path, self.layout), 0)
        path[2] = (.011, 0.)
        with self.assertRaisesRegex(ValueError, "Moving"):
            check.verify_trace(self.row, path, self.layout)

    def test_ray_quantisation(self):
        # The continuous surface gap is under .55, but the nearest discrete
        # ray slightly misses the closest point of this small cylinder.
        angle = math.pi / 720
        radius = .3
        d = .849995
        gap, stop, _ = check.clearance_and_stop((0., 0.),
            [(d*math.cos(angle), d*math.sin(angle), radius)])
        self.assertLess(gap + .2, .55)
        self.assertFalse(stop)
        self.assertTrue(check.clearance_and_stop((0., 0.), [(d, 0., radius)])[1])

    def test_swept_contact(self):
        self.assertTrue(check.hit((0., 0.), (.1, 0.), [(.05, .499, .3)]))
        self.assertFalse(check.hit((0., 0.), (.1, 0.), [(.05, .501, .3)]))
        self.assertTrue(check.hit((5.74, 0.), (5.81, 0.), []))

    def test_first_outward_crossing(self):
        u = {"family": "u_trap", "obstacles": [(-2., -1., .3), (-2., 1., .3)]}
        self.assertEqual(check.first_exit(u, [(-1., 0.), (-2.49, 0.), (-2.5, 0.), (-2.7, 0.)]), 2)
        self.assertIsNone(check.first_exit(u, [(-2.49, 0.)]))
        self.assertIsNone(check.first_exit(self.layout, [(-3., 0.)]))

    def test_rotated_exit(self):
        theta = math.radians(12.)
        def rotate(x, y):
            return (x*math.cos(theta)-y*math.sin(theta)+.1, x*math.sin(theta)+y*math.cos(theta)-.2)
        u = {"family": "u_stress", "stress": {"heading_deg": 12.},
             "obstacles": [(*rotate(-2., -1.), .3), (*rotate(-2., 1.), .3)]}
        self.assertEqual(check.first_exit(u, [rotate(-2.49, .2), rotate(-2.51, .2)]), 1)

    def test_timeout_and_exit_are_independent(self):
        rows = [{**self.row, "family": "u_trap", "exit_step": 22},
                {**self.row, "family": "u_stress", "success": False, "timeout": True,
                 "exit_step": 37, "guard_stop_steps": 76}]
        self.assertEqual(check.aggregate(rows), {"n": 2, "success": 1, "collision": 0, "timeout": 1,
                         "u_n": 2, "u_exit": 2, "u_success": 1, "guard_episodes": 1})

    def test_matched_success_pairs(self):
        win = {"success": True, "path_length_m": 9.}
        fail = {"success": False, "path_length_m": 1.}
        a, b = {"a": win, "b": fail, "c": win}, {"a": fail, "b": win, "c": {**win, "path_length_m": 10.}}
        self.assertEqual(check.paired(a, b), {"paired": 3, "common_success": 1,
                         "gained_goals": 1, "lost_goals": 1, "common_mean_after_minus_before_m": 1.})
        self.assertIsNone(check.paired({"a": win}, {"a": fail})["common_mean_after_minus_before_m"])
        with self.assertRaisesRegex(ValueError, "Pairing"):
            check.paired(a, {"b": win})

    def test_corrupt_hash(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            f = root / "trace"
            f.write_bytes(b"original")
            data = {"trace": hashlib.sha256(b"original").hexdigest()}
            check.check_files(root, data, {"trace"})
            f.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "Changed file"):
                check.check_files(root, data, {"trace"})

    def test_duplicate_or_nan_json(self):
        for text in ('{"id": 1, "id": 2}', '[NaN]'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                check.strict_json(text)


if __name__ == "__main__":
    unittest.main()
