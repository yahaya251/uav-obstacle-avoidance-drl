"""Offline tests for the simulation profile. No Kit, ROS 2 or guest required."""

import copy
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import airframe
from cpu import frozen, segment_gap, sensor_link
from evaluate import actors
import platform_model as pm
import validate_platform as proof


class PlatformTests(unittest.TestCase):
    def test_distinguish_estimated_and_measured_goal_ranges(self):
        from proximity import nearest
        poses = [{"nav_s": 1., "gz_x": .369, "gz_y": 0.}, {"nav_s": 2., "gz_x": .397, "gz_y": 0.}]
        ticks = [{"nav_s": 1., "est": [.39, 0.], "xyz": [.369, 0., 1.65], "guard": 0},
                 {"nav_s": 2., "est": [.347, 0.], "xyz": [.397, 0., 1.65], "guard": 0}]
        self.assertEqual(nearest(poses, ticks, [0., 0.]), (.369, 1., .347, 2., .397, 1, 0, 2))
        poses[1]["nav_s"] = 2.1
        with self.assertRaises(ValueError):
            nearest(poses, ticks, [0., 0.])

    def test_distinct_repeats_only(self):
        from render import extract, verify_pair
        record = extract(HERE / "Fixtures/Review.html")
        with self.assertRaisesRegex(ValueError, "independent acquisition"):
            verify_pair(record, record, HERE / "Fixtures")
        altered = copy.deepcopy(record)
        altered["runs"] = {k: "duplicate/" + k for k in record["runs"]}
        with self.assertRaisesRegex(ValueError, "distinct ULog"):
            verify_pair(record, altered, HERE / "Fixtures")
        altered["isaac"]["cpu_max_error_m"] = 0.1
        with self.assertRaisesRegex(ValueError, "Isaac records differ"):
            verify_pair(record, altered, HERE / "Fixtures")

    def test_exit_clock_and_display_rounding(self):
        from render import extract
        from study import verify_exit
        d = extract(HERE / "Fixtures/Review.html")["isaac"]
        rows = [x for x in d["cases"] if x["split"] != "paired"]
        i = next(i for i, r in enumerate(rows) if r["layout"] == "u_stress-91000" and r["method"] == "PPO")
        layout = next(v for v in d["other_layouts"] if v["id"] == rows[i]["layout"])
        row = rows[i].copy()
        points = np.array(d["paths_mm"][i]) * .001
        verify_exit(row, layout, points, .00072)
        with self.assertRaisesRegex(ValueError, "Wrong time after"):
            verify_exit(dict(row, post_exit_s=0.), layout, points, .00072)
        with self.assertRaisesRegex(ValueError, "Exit and path disagree"):
            verify_exit(dict(row, exit_s=None, post_exit_s=None), layout, points, .00072)
        with self.assertRaisesRegex(ValueError, "Unsuccessful"):
            verify_exit(dict(row, outcome="timeout"), layout, points, .00072)

    def test_fault_matrix_rejects_duplicate_and_overcount(self):
        from check_diagnostics import EXPOSURES, fault_matrix
        rows = [dict(method="PPO", condition=k, layout_seed=1, layout="case-1", changed_flags=0,
                     outcome="success", steps=100) for k in EXPOSURES]
        self.assertEqual(fault_matrix(rows, ["PPO"], [1])["PPO"]["original"]["success"], 1)
        with self.assertRaisesRegex(ValueError, "matrix"):
            fault_matrix(rows + rows[:1], ["PPO"], [1])
        with self.assertRaisesRegex(ValueError, "Edit count"):
            fault_matrix([dict(r, changed_flags=700) for r in rows], ["PPO"], [1])

    def test_regression_layout_pack(self):
        import hashlib
        import json
        from regression_geometry import bank, prepare, payload, EXPECTED, ORIGINAL
        from tempfile import TemporaryDirectory
        fixed = payload()
        self.assertEqual(sorted(bank()), ["u_stress-91000", "u_stress-91005", "u_stress-91020"])
        self.assertEqual(hashlib.sha256(fixed["layouts.json"]).hexdigest(), EXPECTED)
        self.assertEqual(fixed["frozen.py"].replace(EXPECTED.encode(), ORIGINAL.encode()),
                         Path(frozen.__file__).read_bytes())
        with TemporaryDirectory() as scratch:
            root = Path(scratch)
            for cases in ("u_stress-91005+PPO-v1", "u_stress-91006+PPO", "u_stress-91000+APF,u_stress-91000+APF"):
                with self.assertRaises(ValueError):
                    prepare(root, cases)
            prepare(root, "u_stress-91000+APF,u_stress-91020+PPO")
            self.assertEqual(json.loads((root/"layouts.json").read_bytes()), bank())
            with self.assertRaises(FileExistsError):
                prepare(root, "u_stress-91000+APF")

    def test_decimated_scans_keep_timing_and_distinct_support(self):
        from study import check_display_scans
        a = [0.02, -1, 600, *([330]*34)]
        b = [0.32, 600, -1, *([100]*34)]
        c = [0.42, 500, -1, *([101]*34)]
        row = dict(trace=[[.02, 0., 0., 1.]], scans_cm=[a, b, c], nav_s=.46,
                   decision_count=5, missing_sectors=3, capped_returns=2)
        check_display_scans(row)
        for change in (dict(scans_cm=[a, b]), dict(scans_cm=[a, c, b]),
                       dict(scans_cm=[a, [.32, *([-1]*36)], c]), dict(nav_s=.40),
                       dict(scans_cm=[a, b, [.42, 600, *c[2:]]]), dict(missing_sectors=2),
                       dict(missing_sectors=74), dict(missing_sectors=73, capped_returns=5)):
            with self.assertRaises(ValueError):
                check_display_scans(dict(row, **change))

    def test_layout_overlap_and_matching_outcomes(self):
        from loss_pairs import paired, unique_designs, METHODS
        one = dict(layout_seed=1, start=[0, 0], goal=[1, 1], obstacles=[])
        two = dict(one, layout_seed=2, goal=[1, 2])
        unique_designs([two], [one])
        for duplicate in (dict(one, layout_seed=3), dict(two, layout_seed=1)):
            with self.assertRaisesRegex(ValueError, "Repeated"):
                unique_designs([duplicate], [one])
        rows = [dict(layout=str(i), condition="loss6", method=m, outcome=o, steps=steps)
                for i, pair in enumerate((("success", "success"), ("timeout", "success"),
                                          ("success", "timeout"), ("timeout", "timeout")))
                for m, o, steps in zip(METHODS, ("timeout", *pair), (240, 100, 98), strict=True)]
        self.assertEqual(paired(rows, ["0", "1", "2", "3"], "loss6"), [4, 0, 2, 2, 1, 1, 1, 1, "0.200000"])
        self.assertEqual(paired(rows, ["3"], "loss6")[-1], "")
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            paired(rows[1:], ["0", "1"], "loss6")

    def test_gaps_and_alarm_in_every_direction(self):
        # A clipped hit and a missing return share their distance. Only the
        # former can supply one of the three directions needed for retreat.
        for i, (x, y) in enumerate(pm.DIRECTIONS):
            for d, norm, flag in ((5.9, 5.9/6, 1), (6., 1., 1), (8., 1., 1), (41., 1., 0)):
                points = [[d*x, d*y, 0.], [-x, -y, 0.]]
                dist, n, _ = pm.project(points, (0., 0., 0.))
                self.assertAlmostEqual(dist[i]/6, norm)
                self.assertEqual(pm.coverage(np.flatnonzero(n == 0))[i], flag)
            obs = [1.]*36 + [.2, .1, 0., 0.] + [1.]*36
            obs[i] = (pm.STOP-.01)/6
            command = lambda: pm.retreat(obs, (.8, .1), (0., 0.), .1)
            np.testing.assert_allclose(command(), (-.1*x, -.1*y), atol=1e-9)
            for j in range(17, 20):
                k = 40 + (i+j) % 36
                obs[k] = 0.
                self.assertEqual(command(), (0., 0.))
                obs[k] = 1.
            obs[i] = 0.
            self.assertEqual(command(), (0., 0.))

    def test_loss_review_encoding_and_reference_bounds(self):
        import loss_view as viewer
        path = [[-.7, .55], [-.63348, .54751], [-.63348, .54751]]
        parsed = viewer.decode(viewer.pack(path))
        self.assertEqual(parsed, [(-700, 550), (-633, 548), (-633, 548)])
        pool = viewer.generate([path, path])
        self.assertEqual((len(pool["paths"]), pool["index"]), (1, [0, 0]))
        receipt = viewer.receipt(dict(pool, sha256="a"*64, csv="b"*64))
        self.assertEqual((receipt["trajectories"], receipt["samples"]), (2, 6))
        changed = viewer.generate([path, [path[0], [-.634, .547], path[-1]]])
        digest = viewer.receipt(dict(changed, sha256="a"*64, csv="b"*64))
        self.assertNotEqual(receipt["mm_path_sha256"], digest["mm_path_sha256"])
        with self.assertRaisesRegex(ValueError, "jump"):
            viewer.pack([[0., 0.], [1., 0.]])
        with self.assertRaisesRegex(ValueError, "path"):
            viewer.decode("AAAA")
        with self.assertRaisesRegex(ValueError, "references"):
            viewer.validate(dict(pool, rows=[], layouts=[]), {"rows": [], "layouts": []})

    def test_aborted_start_requires_its_own_accepted_retry(self):
        import starts
        tag = "trial/retrained/single_obstacle-50001+PPO"
        case = dict(case_path="startup-20261228-012000-fcccc/single_obstacle-50001+PPO",
                    method="PPO", layout="single_obstacle-50001", log_sha256="a"*64)
        main = dict(runs={"current": "trial/retrained"}, gazebo={"cases": [case]})
        row = dict(attempt=tag, retry=case["case_path"], retry_ulog=case["log_sha256"],
                   decisions=0, session_sha256="f"*64, trace_sha256="b"*64, cause="battery telemetry",
                   abort_ulog="c"*64, age_s=2.6, gap_s=3., unhealthy_frames=1,
                   failsafe_frames=0, landed_disarmed=True)
        starts.verify([row], main, None)
        for change in (dict(landed_disarmed=False), dict(retry="another"), dict(abort_ulog="a"*64),
                       dict(decisions=1), dict(retry_ulog="b"*64), dict(age_s=-1)):
            with self.assertRaises(ValueError):
                starts.verify([dict(row, **change)], main, None)
        with self.assertRaises(ValueError):
            starts.verify([], main, None)
        case["case_path"] = "../single_obstacle-50001+PPO"
        with self.assertRaisesRegex(ValueError, "Unexpected retry"):
            starts.retry_rows(main, None)

    def test_supplement_must_match_the_original_records(self):
        import render
        import regression
        main = render.extract(HERE/"Fixtures/Review.html")
        data = render.extract(HERE/"Fixtures/Transfer.html")
        regression.validate(data, main)
        for key in ("geometry_sha256", "platform_sha256", "actor_sha256", "prior_actor_sha256", "run"):
            with self.assertRaisesRegex(ValueError, "Unmatched"):
                regression.validate(dict(data, **{key:"other"}), main)
        for kind in ("gazebo", "isaac"):
            with self.assertRaisesRegex(ValueError, "matrix"):
                regression.validate(dict(data, **{kind:data[kind][1:]}), main)
        for key, value in (("input_width", 40), ("log_sha256", main["gazebo"]["cases"][0]["log_sha256"]),
                           ("case_path", "regression/unrelated"), ("flags_checked", 1)):
            faulty = copy.deepcopy(data)
            faulty["gazebo"][0][key] = value
            with self.assertRaises(ValueError):
                regression.validate(faulty, main)
        data["isaac"][0]["trace"][0][1] += .01
        with self.assertRaisesRegex(ValueError, "Isaac data"):
            regression.validate(data, main)

    def test_mass_and_axes(self):
        self.assertEqual(pm.AIR["battery_inclusive_kg"], [2.13, 2.36])
        self.assertEqual(pm.AIR["sim_mass_kg"], 2.245)
        self.assertAlmostEqual(pm.RADIUS, math.hypot(.24, .24))
        self.assertAlmostEqual(pm.STOP, pm.RADIUS+.35)
        self.assertAlmostEqual(math.dist(pm.HUBS[0], pm.HUBS[1]), .36)
        settings = pm.command_params()
        for i, (x, y) in enumerate(pm.HUBS):
            self.assertAlmostEqual(x, settings[f"CA_ROTOR{i}_PX"])
            self.assertAlmostEqual(-y, settings[f"CA_ROTOR{i}_PY"])
        self.assertEqual(settings["BAT1_N_CELLS"], 6)
        self.assertEqual(settings["BAT1_CAPACITY"], 5300)
        self.assertEqual(settings["SIM_BAT_DRAIN"], 690)
        self.assertEqual(settings["MPC_XY_VEL_MAX"], 5)
        self.assertEqual(pm.NAV["speed_m_s"], 1)

    def test_no_invalid_overrides(self):
        for obj, key, value in ((pm.AIR, "sim_mass_kg", 3.1), (pm.LASER, "driver_hz", 10),
                                (pm.NAV, "policy_range_m", 40), (pm.LIO, "blind_m", .9),
                                (pm.LASER, "mount", "down"), (pm.PROXY, "rotor_radius_m", .25)):
            with self.subTest(field=key), patch.dict(obj, {key: value}), self.assertRaises(ValueError):
                pm.validate()

    def test_mount(self):
        rotation = pm.rotation(pm.LASER["driver_rpy_deg"])
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(rotation[:, 2], [.5, 0., math.sqrt(.75)], atol=1e-12)
        for phase in (0, 1):
            d = pm.directions(phase)
            self.assertEqual(d.shape, (10000, 3))
            self.assertEqual(len(d)*20, 200000)
            np.testing.assert_allclose(np.linalg.norm(d, axis=1), 1., atol=1e-10)
            elevation = np.rad2deg(np.arcsin((d @ rotation)[:, 2]))
            np.testing.assert_allclose([elevation.min(), elevation.max()], [-7, 52], atol=1e-8)
        self.assertFalse(np.allclose(pm.directions(0), pm.directions(1)))
        with self.assertRaises(ValueError):
            pm.directions(2)

    def test_missing_is_recorded(self):
        row = frozen.load_layouts()["open-50000"]
        points, offset = pm.raycast(row, [0., 0., 1.6575])
        r, n, alarms = pm.project(points, offset)
        self.assertEqual(np.flatnonzero(n == 0).tolist(), list(range(13, 24)))
        self.assertTrue(np.allclose(r, 6.))
        self.assertEqual(alarms, 0)
        self.assertTrue(0 < n.sum() < len(points) < pm.POINTS)

    def test_distance_and_height_gating(self):
        data = [[.09, 0., 0.], [0., .15, 0.], [-.42, 0., 0.], [0., -2., 0.],
                [1., 0., .9], [0., -41., 0.], [np.nan, 0., 0.]]
        r, n, alarms = pm.project(data, [0., 0., 0.])
        self.assertEqual(alarms, 1)
        np.testing.assert_allclose(r[::9], [6., 0., .42, 2.])
        np.testing.assert_array_equal(n[::9], [0, 1, 1, 1])

    def test_first_intersection(self):
        alt = pm.HEIGHT/2 + 1.5
        row = dict(obstacles=[[2., 0., .4], [3., 0., .7]])
        r, _, _ = pm.project(*pm.raycast(row, [0., 0., alt]))
        self.assertAlmostEqual(r[0], 1.6, delta=.005)
        with self.assertRaises(ValueError):
            pm.raycast(row, [7., 0., alt])

    def test_segment_crosses_even_if_endpoints_are_clear(self):
        layout = dict(obstacles=[[0., 0., .2]])
        self.assertLess(segment_gap(layout, np.array([-1., 0.]), np.array([1., 0.])), 0.)
        self.assertGreater(segment_gap(layout, np.array([-1., .6]), np.array([1., .6])), 0.)

    def test_far_and_absent_are_distinct(self):
        r, counts, near = pm.project([[7., 0., 0.], [0., 6., 0.], [-.25, 0., 0.]], [0., 0., 0.])
        flags = pm.coverage(np.flatnonzero(counts == 0))
        self.assertEqual((r[0], flags[0]), (6., 1.))
        self.assertEqual((r[9], flags[9]), (6., 1.))
        self.assertEqual((r[27], flags[27]), (6., 0.))
        self.assertEqual((r[18], flags[18], near), (0., 1., 1))
        with self.assertRaises(ValueError):
            pm.coverage(range(36))
        with self.assertRaises(ValueError):
            pm.coverage([3, 3])
        with self.assertRaises(ValueError):
            pm.validate_observation([.4]*36+[0.]*4+flags)
        with self.assertRaises(ValueError):
            pm.validate_observation([1.]*36+[0.]*4+[0.]*36)

    def test_live_sensor_rejects_untrustworthy_frames(self):
        from unittest.mock import Mock
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as folder:
            def sample(stamp, point, count=1):
                reader = Mock()
                def push(now, meta, buf, capacity):
                    meta[0] = stamp
                    buf[:3] = point
                    return count
                reader.latest_cloud.side_effect = push
                return sensor_link.Sensor(reader, Path(folder))
            sensor = sample(1., (7., 0., 0.))
            r, frame = sensor.read(1.1, 1)
            self.assertEqual((r[0], r[1]), (1., 1.))
            self.assertEqual(pm.coverage(frame["missing"])[:2], [1., 0.])
            with self.assertRaisesRegex(RuntimeError, "repeated"):
                sensor.read(1.11, 2)
            for stamp, point, count, message in [
                    (.849, (1., 0., 0.), 1, "Stale"),
                    (1.001, (1., 0., 0.), 1, "Stale"),
                    (.99, (1., 0., 1.), 1, "Empty observation"),
                    (.99, (float("nan"), 0., 0.), 1, "Invalid sensor"),
                    (.99, (1., 0., 0.), 0, "Missing Gazebo")]:
                with self.subTest(message=message, stamp=stamp), self.assertRaisesRegex(RuntimeError, message):
                    sample(stamp, point, count).read(1., 1)

    def test_flag_changes_output_of_retrained_actor_only(self):
        r, n, _ = pm.project(*pm.raycast(frozen.load_layouts()["open-50000"], [0., 0., 1.6575]))
        view = [*(r/6), .35, 0., 0., 0., *pm.coverage(np.flatnonzero(n == 0))]
        counterfactual = view[:40]+[1.]*36
        for folder in ("Prior", "Fixtures"):
            sensor_link.controller.HERE = HERE / folder
            sensor_link.controller.actor.cache_clear()
            a, b = (sensor_link.action("PPO", obs) for obs in (view, counterfactual))
            if folder == "Prior":
                self.assertEqual(a, b)
            else:
                self.assertGreater(math.dist(a, b), 1e-5)
                with self.assertRaises(ValueError):
                    sensor_link.controller.action("PPO", view[:40])

    def test_single_flag_changes_are_reproducible(self):
        import flag_example as probe
        page = probe.render.extract(HERE/"Fixtures/Review.html")
        row, = (r for r in page["gazebo"]["cases"] if r["method"] == "PPO" and r["layout"] == probe.CASE)
        sample = probe.json.loads((HERE/"Fixtures"/probe.filename).read_bytes())
        probe.verify(sample,row)
        self.assertEqual(len(sample["changed"]), 23)
        delta = next(v for v in sample["changed"] if v["sector"] == 13)
        self.assertAlmostEqual(delta["delta"], .02533235)
        corrupt = copy.deepcopy(sample)
        corrupt["changed"][0]["raw"][0] -= .0001
        with self.assertRaisesRegex(ValueError, "one-flag"):
            probe.verify(corrupt, row)
        with self.assertRaisesRegex(ValueError, "Different flight"):
            probe.verify(dict(sample, log_sha256="0"*64), row)
        invalid = sample["obs"].copy()
        invalid[13] = .50
        with self.assertRaises(ValueError):
            probe.infer(invalid)

    def test_flag_probe_never_changes_guard_or_replay_state(self):
        from flag_response import probe, summarize
        sensor_link.controller.HERE = HERE/"Fixtures"
        sensor_link.controller.actor.cache_clear()
        observed = [1.]*36+[.4, .1, 0., 0.]+[1.]*36
        observed[0] = (pm.STOP-.01)/6
        observed[58] = 0.
        tracker = sensor_link.PlatformTracker()
        copy0 = copy.deepcopy(observed)
        reference = sensor_link.PlatformTracker()
        for i in range(2):
            a, b = probe(tracker, "PPO", observed, (.1, .0), .1)
            self.assertEqual(a, reference.step("PPO", observed, (.1, .0), .1))
            self.assertEqual(observed, copy0)
            self.assertEqual(tracker.__dict__, reference.__dict__)
            self.assertNotEqual(a[0], b[0])
            self.assertEqual(a[1:], b[1:])
            self.assertEqual(a[3], 1)
        stats = summarize([(True, True, .2, .0), (True, False, .4, .05),
                           (False, False, 0., 0.)])
        self.assertEqual(stats["raw_changed"], "2")
        self.assertEqual(stats["ff_changed"], "1")
        self.assertEqual(stats["ff_mixed_changed"], "0")
        self.assertEqual(stats["mean_raw_delta"], "0.20000000")

    def test_guard_both_methods(self):
        sensor_link.controller.HERE = HERE / "Fixtures"
        sensor_link.controller.actor.cache_clear()
        for method in ("APF", "PPO"):
            for mode in ("far", "soft", "hard", "alarm", "opposed", "unseen", "narrow"):
                tracker = sensor_link.PlatformTracker()
                d = {"far": pm.STOP+.1, "hard": pm.HARD_STOP-.001, "alarm": 0.}.get(mode, pm.STOP-.01)
                obs = [d / 6]+[1.]*35+[.5, 0., 0., 0.]+[1.]*36
                if mode == "opposed":
                    obs[12] = d / 6
                if mode == "unseen":
                    obs[40+17] = 0.
                if mode == "narrow":
                    obs[19] = (pm.STOP+.03)/6
                _, v, ref, stopped = tracker.step(method, obs, (0., 0.), .1)
                self.assertEqual(stopped, mode not in ("soft", "far"))
                self.assertLessEqual(math.hypot(*v), .100001)
                self.assertEqual(tracker.retreat_steps, int(mode == "soft"))
                if stopped:
                    self.assertEqual(v, (0., 0.))
                    self.assertEqual(ref, (0., 0.))
                elif mode == "soft":
                    self.assertLess(v[0], 0.)
                    self.assertLess(ref[0], 0.)
                    self.assertEqual(pm.retreat(obs, (0., 0.), (0., 0.), .1), (0., 0.))
                    self.assertEqual(pm.retreat(obs, (1., 0.), (1., 0.), .1), (0., 0.))

    def test_artifact(self):
        policies = actors(HERE / "Fixtures")
        self.assertNotEqual(policies["PPO"], policies["PPO-frozen"])

    def test_sdf_generator(self):
        # Minimal synthetic actuator template. No exported vendor models.
        def template(source):
            root = ET.Element("sdf")
            model = ET.SubElement(root, "model")
            if "x500_base" in str(source):
                ET.SubElement(model, "pose")
                for name in ["base_link"]+[f"rotor_{i}" for i in range(4)]:
                    link = ET.SubElement(model, "link", name=name)
                    ET.SubElement(link, "pose")
                    ET.SubElement(link, "collision", name="old")
                    inertial = ET.SubElement(link, "inertial")
                    ET.SubElement(inertial, "mass")
                    inertia = ET.SubElement(inertial, "inertia")
                    for tag in ("ixx", "iyy", "izz"):
                        ET.SubElement(inertia, tag)
            else:
                for index in range(4):
                    motor = ET.SubElement(model, "plugin", name="gz::sim::systems::MulticopterMotorModel")
                    ET.SubElement(motor, "motorNumber").text = str(index)
                    ET.SubElement(motor, "jointName").text = f"rotor_{index}_joint"
            return ET.ElementTree(root)

        for layout in frozen.load_layouts().values():
            with patch.object(ET, "parse", side_effect=template):
                model = airframe.vehicle(HERE, layout)
            world = ET.Element("world")
            world.append(model)
            proof.check_world(world, layout)
            bad = copy.deepcopy(world)
            bad.find("model/link/inertial/mass").text = "0.25"
            with self.assertRaises(ValueError):
                proof.check_world(bad, layout)


if __name__ == "__main__":
    unittest.main(verbosity=2)
