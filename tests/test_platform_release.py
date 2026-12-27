"""Portable, standard-library checks for the recorded hardware-profile study."""

import csv
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import unittest

HERE = Path(__file__).resolve().parents[1] / "research" / "Platform"
DATA = HERE / "Fixtures"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class ReviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spec = json.loads((HERE / "qingyun2.json").read_bytes())
        cls.winner = json.loads((DATA / "winner.json").read_bytes())
        html = (DATA / "Review.html").read_text(encoding="utf-8")
        encoded, = (r for r in html.splitlines() if r.startswith("const D="))
        cls.review = json.loads(encoded[8:-1])
        with (DATA / "outcomes.csv").open(encoding="ascii", newline="") as stream:
            cls.rows = list(csv.DictReader(stream))

    def test_asset_identity_and_selection(self):
        q = self.winner
        self.assertEqual(self.review["selection"], q)
        self.assertEqual(q["actor_sha256"], sha(DATA / "actor_v2.json"))
        self.assertEqual(q["platform_sha256"], sha(HERE / "qingyun2.json"))
        self.assertEqual(q["platform_sha256"], self.review["platform_sha256"])
        self.assertEqual(q["trainer_adapter_sha256"], sha(HERE.parent / "FlightStudy" / "Policy" / "train.py"))
        self.assertEqual(q["protocol_sha256"], sha(HERE.parent / "FlightStudy" / "Protocol.json"))
        actor = json.loads((DATA / "actor_v2.json").read_bytes())
        self.assertEqual((actor["seed"], actor["source_sha256"]), (q["seed"], q["model_sha256"]))
        self.assertEqual({s["seed"] for s in q["scores"]}, {7, 17, 27})
        for s in q["scores"]:
            self.assertEqual(s["successes"], s["standard"] + s["varied"])
        ranked = sorted(q["scores"], key=lambda s: (-s["successes"], -s["u_arrivals"], s["steps"], s["seed"]))
        self.assertEqual(ranked[0]["seed"], q["seed"])
        self.assertLess(q["export_max_absolute_error"], 1e-5)
        self.assertEqual(len(actor["layers"]), 3)
        for layer, (m, n) in zip(actor["layers"], [(128, 40), (128, 128), (2, 128)]):
            self.assertEqual(len(layer["bias"]), m)
            self.assertEqual(len(layer["weight"]), m)
            self.assertTrue(all(len(row) == n and all(map(math.isfinite, row)) for row in layer["weight"]))
            self.assertTrue(all(map(math.isfinite, layer["bias"])))

    def test_profile_semantics(self):
        a, l, nav = (self.spec[k] for k in ("airframe", "lidar", "navigation"))
        self.assertEqual(a["envelope_m"], [.48, .48, .315])
        self.assertEqual(a["sim_mass_kg"], sum(a["battery_inclusive_kg"]) / 2)
        self.assertEqual(a["battery"]["capacity_mAh"], 5300)
        self.assertEqual(l["azimuth_samples"] * l["elevation_samples"] * l["driver_hz"], 200000)
        self.assertEqual(l["driver_rpy_deg"], [0, -30, 180])
        self.assertEqual(nav["sector_count"] + 4, 40)
        self.assertLess(nav["speed_m_s"], a["configured_limit_m_s"])
        self.assertLess(nav["policy_range_m"], l["range_by_reflectivity_m"]["10"])
        self.assertFalse(any(v for k, v in self.spec["proxy"].items() if k.endswith("_measured")))

    def test_stratification_and_timeouts(self):
        self.assertEqual(len(self.rows), 336)
        self.assertEqual(len({(r["track"], r["controller"], r["layout"]) for r in self.rows}), 336)
        methods = {"APF", "PPO-frozen", "PPO"}
        counts = Counter((r["track"], r["split"], r["controller"]) for r in self.rows)
        expected = {(engine, group, method): n for engine, group, n in
                    (("Isaac Lab", "paired", 6), ("Isaac Lab", "standard", 60),
                     ("Isaac Lab", "varied", 40), ("Gazebo", "paired", 6)) for method in methods}
        self.assertEqual(counts, expected)
        for row in self.rows:
            outcome = row["outcome"]
            self.assertIn(outcome, {"success", "timeout", "collision"})
            if outcome == "timeout":
                self.assertGreaterEqual(float(row["navigation_s"]), 24)
            if outcome == "success":
                self.assertLessEqual(float(row["goal_distance_m"]), .35001)
            if row["track"] == "Gazebo":
                self.assertIn(row["integration"], {"True", "False"})
                self.assertGreater(int(row["decision_count"]), 0)

    def test_recorded_coverage(self):
        layouts = {layout["id"] for layout in self.review["layouts"]}
        self.assertEqual(len(layouts), 6)
        for key, label in (("isaac", "Isaac Lab"), ("gazebo", "Gazebo")):
            cases = self.review[key]["cases"]
            results = {(r["layout"], r["method"]): r["outcome"] for r in cases}
            self.assertEqual(len(results), len(cases))
            self.assertEqual(results, {(r["layout"], r["controller"]): r["outcome"]
                                      for r in self.rows if r["track"] == label})
            paired = [r for r in cases if r.get("split", "paired") == "paired"]
            self.assertEqual(set(r["layout"] for r in paired), layouts)
        flights = self.review["gazebo"]["cases"]
        self.assertEqual(len({r["log_sha256"] for r in flights}), 18)
        for row in flights:
            self.assertEqual(row["profile"], "qingyun2")
            self.assertEqual(row["cloud_samples"], math.ceil(row["decision_count"] / 40))
            self.assertLessEqual(row["max_cloud_age_s"], .15)
            self.assertTrue(all(len(s) == 37 and all(-1 <= x <= 600 for x in s[1:]) for s in row["scans_cm"]))
            self.assertAlmostEqual(row["trace"][-1][0], row["nav_s"], places=3)

    def test_goal_proximity_at_simultaneous_ticks(self):
        with (DATA / "proximity.csv").open(encoding="ascii", newline="") as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 36)
        expected = {r["log_sha256"]: r for page in (self.review, self.review["replication"])
                    for r in page["gazebo"]["cases"]}
        self.assertEqual({r["log_sha256"] for r in rows}, set(expected))
        for row in rows:
            case = expected[row["log_sha256"]]
            self.assertEqual((row["controller"], row["layout"], row["outcome"]),
                             (case["method"], case["layout"], case["outcome"]))
            self.assertLessEqual(float(row["min_pose_gap_m"]), float(row["pose_gap_at_estimate_time_m"]))
            self.assertEqual(case["guard_steps"], int(row["guard_ticks"]))
            self.assertEqual(case["decision_count"], int(row["decisions"]))
        item, = (r for r in rows if r["acquisition"] == "qyrepeat01-prior/baseline"
                 and r["layout"] == "single_obstacle-50001" and r["controller"] == "PPO-frozen")
        self.assertEqual(item["outcome"], "timeout")
        self.assertEqual(int(item["estimate_ticks_in_goal"]), 1)
        self.assertLess(float(item["min_estimated_gap_m"]), .35)
        self.assertGreater(float(item["min_pose_gap_m"]), .35)
        self.assertAlmostEqual(float(item["estimate_time_s"]), 13.5, places=4)

    def test_repeated_flights_are_distinct(self):
        repeat = self.review["replication"]
        first = self.review["gazebo"]["cases"]
        second = repeat["gazebo"]["cases"]
        self.assertEqual(len(second), 18)
        self.assertEqual(len({r["log_sha256"] for r in first + second}), 36)
        self.assertEqual(repeat["isaac_raw_sha256"]["layouts.json"],
                         self.review["isaac"]["raw_sha256"]["layouts.json"])
        self.assertFalse(set(self.review["runs"].values()) & set(repeat["runs"].values()))
        with (DATA / "replication.csv").open(encoding="ascii", newline="") as stream:
            table = list(csv.DictReader(stream))
        keys = {(r["layout"], r["method"]) for r in first}
        self.assertEqual(len(table), len(keys))
        self.assertEqual(keys, {(r["layout"], r["method"]) for r in second})
        by_key = {(r["layout"], r["controller"]): r for r in table}
        self.assertEqual(keys, set(by_key))
        for r in second:
            item = by_key[r["layout"], r["method"]]
            for key in ("firmware", "stack", "observer", "pace", "lidar_binary_sha256", "platform_sha256"):
                self.assertEqual(r[key], first[0][key])
            self.assertEqual(item["outcome"], r["outcome"])
            self.assertEqual(item["log_sha256"], r["log_sha256"])
            self.assertEqual(item["integration"], str(r["integration_pass"]))
            self.assertAlmostEqual(float(item["navigation_s"]), r["nav_s"], places=3)
            self.assertEqual(r["cloud_samples"], math.ceil(r["decision_count"] / 40))
            self.assertLessEqual(r["max_cloud_age_s"], .15)
            self.assertAlmostEqual(r["trace"][-1][0], r["nav_s"], places=3)
            if r["outcome"] == "success":
                self.assertLessEqual(r["goal_m"], .35001)
                self.assertLessEqual(r["nav_s"], 24.00001)
            elif r["outcome"] == "timeout":
                self.assertGreaterEqual(r["nav_s"], 24)
            else:
                self.assertEqual(r["outcome"], "collision")
        for method, counts in repeat["gazebo"]["counts"].items():
            labels = Counter(r["outcome"] for r in second if r["method"] == method)
            for label in ("timeout", "success", "collision"):
                self.assertEqual(counts[label], labels[label])


if __name__ == "__main__":
    unittest.main()
