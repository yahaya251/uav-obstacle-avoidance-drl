"""Portable, standard-library checks for the recorded hardware-profile study."""

from base64 import b64decode
import csv
import struct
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


def embedded(name):
    html = (DATA / name).read_text(encoding="utf-8")
    encoded, = (r for r in html.splitlines() if r.startswith("const D="))
    return json.loads(encoded[8:-1])


def table(name):
    with (DATA / name).open(encoding="ascii", newline="") as source:
        return list(csv.DictReader(source))


def arrivals(rows, method, conditions):
    return [sum(row["method"] == method and row["condition"] == condition and row["outcome"] == "success"
                for row in rows) for condition in conditions]


class ReviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spec = json.loads((HERE / "qingyun2.json").read_bytes())
        cls.winner = json.loads((DATA / "winner.json").read_bytes())
        cls.review = embedded("Review.html")
        cls.rows = table("outcomes.csv")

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
        self.assertEqual(self.review["schema"], "qingyun-review/2")
        self.assertEqual(q["input_width"], 76)
        self.assertEqual(actor["input_width"], 76)
        self.assertEqual(len(actor["layers"]), 3)
        for layer, (m, n) in zip(actor["layers"], [(128, 76), (128, 128), (2, 128)]):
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
        self.assertEqual(2*nav["sector_count"] + 4, 76)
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
            self.assertLessEqual(float(row["estimate_time_s"]), case["nav_s"]+.0001)
            self.assertLessEqual(abs(float(row["pose_gap_at_estimate_time_m"])-float(row["min_estimated_gap_m"])),
                                 case["max_position_difference_m"]+.00001)
            if int(row["estimate_ticks_in_goal"]):
                self.assertLessEqual(float(row["min_estimated_gap_m"]), .350001)
            if row["outcome"] == "success":
                self.assertLessEqual(float(row["min_pose_gap_m"]), .350001)
            else:
                self.assertGreater(float(row["min_pose_gap_m"]), .349999)

    def test_distinct_ranges_in_recorded_scan(self):
        case, = (x for x in self.review["gazebo"]["cases"] if x["layout"] == "single_obstacle-50001"
                 and x["method"] == "PPO")
        scan, = (v for v in case["scans_cm"] if v[0] == 4.204)
        self.assertEqual([scan[k+1] for k in (0, 5, 13)], [600, 557, -1])
        self.assertGreater(case["missing_sectors"], 0)
        self.assertGreater(case["capped_returns"], 0)
        self.assertEqual(case["input_width"], 76)

    def test_transfer_records_and_startup_ledger(self):
        page = embedded("Transfer.html")
        first, second = self.review, self.review["replication"]
        self.assertEqual(page["actor_sha256"], self.winner["actor_sha256"])
        self.assertEqual(page["prior_actor_sha256"], sha(HERE / "Prior" / "actor_v2.json"))
        self.assertEqual(page["platform_sha256"], self.winner["platform_sha256"])
        self.assertEqual(second["runs"]["current"], page["run"]+"/retrained")
        layouts = {f"u_stress-{k}" for k in (91000, 91005, 91020)}
        self.assertEqual(set(page["layouts"]), layouts)
        for layout in first["isaac"]["other_layouts"]:
            if layout["id"] in layouts:
                self.assertEqual(layout, page["layouts"][layout["id"]])
        rows = table("transfer.csv")
        self.assertEqual(len(rows), 18)
        by_key = {(r["track"], r["layout"], r["method"]): r for r in rows}
        initial = {(r["layout"], r["method"]): r for r in first["isaac"]["cases"] if r["layout"] in layouts}
        self.assertEqual(len(initial), 9)
        for group in ("isaac", "gazebo"):
            self.assertEqual(len(page[group]), 9)
            self.assertEqual({(r["layout"], r["method"]) for r in page[group]}, set(initial))
            for item in page[group]:
                key = item["layout"], item["method"]
                row = by_key[(group, *key)]
                self.assertEqual(row["outcome"], item["outcome"])
                self.assertAlmostEqual(float(row["nav_s"]), item["trace"][-1][0], places=3)
                if group == "isaac":
                    self.assertTrue(all(item[k] == v for k, v in initial[key].items()))
                else:
                    self.assertEqual(item["log_sha256"], row["log_sha256"])
                    self.assertEqual(item["flags_checked"], item["decision_count"] * 36)
                    self.assertEqual(item["contacts"] > 0, item["outcome"] == "collision")
        all_cases = first["gazebo"]["cases"] + second["gazebo"]["cases"] + page["gazebo"]
        used = {r["log_sha256"] for r in all_cases}
        self.assertEqual(len(used), 45)
        ledger = json.loads((DATA/"starts.json").read_bytes())
        retries = {r["log_sha256"]: r["case_path"] for r in all_cases if r["case_path"].startswith("startup-")}
        self.assertEqual(len(ledger), len(retries))
        self.assertEqual({r["retry_ulog"]: r["retry"] for r in ledger}, retries)
        for record in ledger:
            self.assertEqual(record["decisions"], 0)
            if record["cause"] == "battery telemetry":
                self.assertTrue(record["landed_disarmed"])
                self.assertNotIn(record["abort_ulog"], used)
                used.add(record["abort_ulog"])
            else:
                self.assertEqual(record["cause"], "model attachment")
                self.assertIs(record["armed"], False)

    def test_actor_intervention_pairs_trajectories_without_new_weights(self):
        original = [r for r in table("kit_loss.csv") if r["method"] == "PPO"]
        ones = table("actor_input.csv")
        receipt = json.loads((DATA/"actor_input.json").read_bytes())
        self.assertEqual(len(original), 1400)
        self.assertEqual(receipt["actor"], self.winner["actor_sha256"])
        self.assertEqual(receipt["setup"], sha(DATA/"kit_loss.json"))
        self.assertEqual(receipt["sha256"], sha(DATA/"actor_input.csv"))
        self.assertEqual(receipt["script"], sha(HERE/"actor_input.py"))
        self.assertEqual(receipt["rank_seed"], 38205)
        joint = Counter()
        for a, b in zip(original, ones, strict=True):
            self.assertEqual((a["layout"], a["condition"]), (b["layout"], b["condition"]))
            self.assertIn(b["outcome"], {"timeout", "success"})
            joint[(a["condition"], a["outcome"], b["outcome"])] += 1
            if b["condition"] == "loss6" and b["outcome"] == "timeout":
                self.assertTrue(b["layout"].startswith("u_"))
        conditions = ("original", "loss1", "loss3", "loss6", "stuck3", "false1", "false3")
        for k, n in zip(conditions, (200, 200, 200, 159, 163, 200, 200), strict=True):
            self.assertEqual(joint[k, "success", "success"], n)
            self.assertEqual(joint[k, "timeout", "success"], 0)
            self.assertEqual(joint[k, "timeout", "timeout"], 3 if k == "stuck3" else 0)
            report = receipt["comparison"][k]
            self.assertEqual(report["all_ones"], n)
            self.assertEqual(joint[k, "success", "timeout"], report["observed_only"])

    def test_one_step_response_keeps_negative_controls(self):
        cases = {}
        for page in (self.review, self.review["replication"]):
            for flight in page["gazebo"]["cases"]:
                mode = "current" if flight["method"] == "PPO" else "frozen"
                cases[flight["log_sha256"]] = (page["runs"][mode], flight)
        rows = table("flag_response.csv")
        self.assertEqual(len(rows), 36)
        self.assertEqual(set(cases), {r["ulog_sha256"] for r in rows})
        totals = Counter()
        for r in rows:
            run, flight = cases[r["ulog_sha256"]]
            self.assertEqual((r["run"], r["layout"], r["method"], int(r["decisions"])),
                             (run, flight["layout"], flight["method"], flight["decision_count"]))
            self.assertLessEqual(int(r["mixed"]), int(r["with_missing"]))
            self.assertLessEqual(int(r["with_missing"]), int(r["decisions"]))
            for field in ("raw", "ff"):
                self.assertLessEqual(int(r[field+"_mixed_changed"]), int(r["mixed"]))
                self.assertLessEqual(int(r[field+"_changed"]), int(r["with_missing"]))
                self.assertLessEqual(float(r["mean_"+field+"_delta"]), float(r["max_"+field+"_delta"]))
                if r["method"] != "PPO":
                    self.assertEqual(int(r[field+"_changed"]), 0)
                    self.assertEqual(float(r["max_"+field+"_delta"]), 0)
            if r["method"] == "PPO":
                totals.update({k: int(r[k]) for k in ("decisions", "with_missing", "mixed", "raw_changed",
                                                       "ff_changed", "raw_mixed_changed", "ff_mixed_changed")})
        self.assertEqual(totals, dict(decisions=1523, with_missing=1421, mixed=1346, raw_changed=1421,
                                      ff_changed=1330, raw_mixed_changed=1346, ff_mixed_changed=1309))

    def test_paired_counts_recover_the_full_panel(self):
        indexed = {(r["condition"], r["layout"], r["method"]): r for r in table("kit_loss.csv")}
        groups = table("loss_pairs.csv")
        layouts = {k for _, k, _ in indexed}
        families = {k.rsplit("-", 1)[0] for k in layouts} | {"all"}
        self.assertEqual(len(groups), 49)
        self.assertEqual({(r["condition"], r["family"]) for r in groups},
                         {(cond, f) for cond, _, _ in indexed for f in families})
        for r in groups:
            family, condition = r["family"], r["condition"]
            keys = {k for k in layouts if family == "all" or k.rsplit("-", 1)[0] == family}
            self.assertEqual(len(keys), int(r["layouts"]))
            apf, prior, new = [{k for k in keys if indexed[condition, k, m]["outcome"] == "success"}
                               for m in ("APF", "PPO-frozen", "PPO")]
            both = prior & new
            for key, group in (("apf", apf), ("prior", prior), ("new", new), ("both_ppo", both),
                               ("prior_only", prior-new), ("new_only", new-prior),
                               ("neither_ppo", keys-(prior | new))):
                self.assertEqual(int(r[key]), len(group), (condition, family, key))
            if not both:
                self.assertEqual(r["joint_prior_minus_new_s"], "")
                continue
            delta = sum(int(indexed[condition, k, "PPO-frozen"]["steps"]) -
                        int(indexed[condition, k, "PPO"]["steps"]) for k in both)
            self.assertAlmostEqual(float(r["joint_prior_minus_new_s"]), delta / (10 * len(both)), delta=5.1e-7)

    def test_partial_observation_panel(self):
        replay = embedded("Loss.html")
        summary = json.loads((DATA/"kit_loss.json").read_bytes())
        receipt = json.loads((DATA/"Loss.paths.json").read_bytes())
        self.assertEqual(summary["paths"], receipt["archive_sha256"])
        self.assertEqual(summary["csv"], receipt["csv_sha256"])
        self.assertEqual(summary["csv"], sha(DATA/"kit_loss.csv"))
        self.assertEqual(replay["sha256"], summary["paths"])
        self.assertEqual(replay["csv"], summary["csv"])
        self.assertEqual(replay["actors"]["PPO"], self.winner["actor_sha256"])
        self.assertEqual(replay["actors"]["PPO-frozen"], sha(HERE/"Prior"/"actor_v2.json"))
        self.assertEqual(replay["dt"], .1)
        rows = table("kit_loss.csv")
        self.assertEqual(len(rows), 4200)
        self.assertEqual(len({(v["method"], v["condition"], v["layout"]) for v in rows}), 4200)
        self.assertEqual(len({v["layout"] for v in rows}), 200)
        self.assertEqual(arrivals(rows, "PPO", replay["conditions"]), [200, 200, 200, 200, 197, 200, 200])
        self.assertEqual(arrivals(rows, "PPO-frozen", replay["conditions"]), [200, 200, 185, 74, 138, 200, 200])
        self.assertEqual(replay["conditions"], ["original","loss1","loss3","loss6","stuck3","false1","false3"])
        self.assertEqual(replay["methods"], ["APF", "PPO-frozen", "PPO"])
        digest = hashlib.sha256()
        poses = 0
        self.assertEqual(len(replay["paths"]), len(set(replay["paths"])))
        self.assertEqual(list(dict.fromkeys(replay["index"])), list(range(len(replay["paths"]))))
        for i, (row, score, idx) in enumerate(zip(rows, replay["rows"], replay["index"], strict=True)):
            self.assertEqual((row["method"], row["condition"], row["layout"]),
                             (replay["methods"][i//1400], replay["conditions"][(i//200)%7], replay["layouts"][i%200]["id"]))
            self.assertEqual(score, [row["outcome"], int(row["steps"]), int(row["hold_steps"]),
                                    int(row["retreat_steps"]), int(row["changed_flags"]),
                                    float(row["min_clearance_m"]), float(row["goal_m"])])
            data = b64decode(replay["paths"][idx], validate=True)
            self.assertEqual(len(data), 4 + 2*score[1])
            self.assertEqual(list(struct.unpack_from("<hh", data)), replay["layouts"][i%200]["start"])
            digest.update(struct.pack("<I", len(data)))
            digest.update(data)
            poses += 1+score[1]
        self.assertEqual(poses, receipt["samples"])
        self.assertEqual((len(rows), poses), (receipt["trajectories"], 646690))
        self.assertEqual(digest.hexdigest(), receipt["mm_path_sha256"])
        failed = {v["layout"]: int(v["hold_steps"]) for v in rows if v["method"] == "PPO" and v["outcome"] != "success"}
        self.assertEqual(failed, {r["layout"]: r["holds"] for r in replay["holds"]})
        self.assertEqual({k[-5:] for k in failed}, {"94087", "95003", "95031"})

    def test_training_variants_and_validation(self):
        val = table("validation.csv")
        self.assertEqual(len(val), 840)
        self.assertEqual({int(r["layout_seed"]) for r in val} & {int(r["layout_seed"]) for r in table("loss.csv")}, set())
        self.assertEqual([sum(r["method"] == m and r["outcome"] == "success" and r["condition"] != "original"
                              for r in val) for m in "AB"], [289, 360])
        self.assertEqual(sha(DATA/"validation.csv"), json.loads((DATA/"validation.json").read_bytes())["csv_sha256"])
        cells = table("components.csv")
        self.assertEqual(len(cells), 21000)
        self.assertEqual(len({(r["seed"],r["model"],r["condition"],r["layout"]) for r in cells}), 21000)
        totals = Counter((r["seed"], r["model"], r["condition"], r["outcome"]) for r in cells)
        records = table("contrasts.csv")
        self.assertEqual(len(records), 105)
        self.assertEqual(len({(r["seed"],r["variant"],r["condition"]) for r in records}), 105)
        for r in records:
            for outcome in ("success", "timeout", "collision"):
                self.assertEqual(int(r[outcome]), totals[r["seed"],r["variant"],r["condition"],outcome])
            self.assertEqual(int(r["n"]), 200)

    def test_regressions_and_paths(self):
        data = self.review["isaac"]
        self.assertEqual(data["stage"]["flags_checked"], 106 * 36)
        self.assertEqual(data["stage"]["input_width"], 76)
        self.assertEqual(len(data["other_layouts"]), 100)
        cases = [r for r in data["cases"] if r["split"] != "paired"]
        self.assertEqual(len(data["paths_mm"]), 300)
        regression = {f"u_stress-{i}" for i in (91000, 91005, 91020)}
        seen = set()
        for row, path in zip(cases, data["paths_mm"], strict=True):
            self.assertEqual(len(path), row["steps"]+1)
            self.assertTrue(all(len(x)==2 and all(type(v) is int and abs(v)<6000 for v in x) for x in path))
            self.assertLessEqual(row["missing_sectors"] + row["capped_returns"], 36*row["steps"])
            if row["layout"] in regression and row["method"] == "PPO":
                self.assertEqual(row["outcome"], "success")
                self.assertGreater(row["retreat_steps"], 0)
                self.assertEqual(row["guard_steps"], 0)
                self.assertNotEqual(path[0], path[1])
                seen.add(row["layout"])
        self.assertEqual(regression, seen)

    def test_return_provenance(self):
        for data in (self.review, self.review["replication"]):
            for row in data["gazebo"]["cases"]:
                self.assertEqual(row["flags_checked"], 36 * row["decision_count"])
                self.assertEqual(row["input_width"], 76)
                self.assertGreater(row["missing_sectors"], 0)
                # A return beyond the cap depends on geometry. Both stalled
                # APF traces saw only near surfaces and uncovered sectors.
                self.assertGreaterEqual(row["capped_returns"], 0)
                self.assertLess(row["missing_sectors"] + row["capped_returns"], row["flags_checked"])
            cases = data["gazebo"]["cases"]
            self.assertEqual({(r["layout"], r["method"]) for r in cases if not r["capped_returns"]},
                             {("u_trap-50004", "APF"), ("u_trap-50009", "APF")})
            self.assertEqual(sum(r["capped_returns"] for r in cases), 16686)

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
