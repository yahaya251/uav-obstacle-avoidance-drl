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

    def test_guard_both_methods(self):
        sensor_link.controller.HERE = HERE / "Fixtures"
        sensor_link.controller.actor.cache_clear()
        for m in ("APF", "PPO"):
            tracker = sensor_link.PlatformTracker()
            for distance in (pm.STOP+.1, pm.STOP-.001):
                obs = [distance / 6]+[1.]*35+[.5, 0., 0., 0.]
                _, v, _, stopped = tracker.step(m, obs, (0., 0.), .1)
                self.assertEqual(stopped, distance <= pm.STOP)
                self.assertLessEqual(math.hypot(*v), .100001)
                if stopped:
                    self.assertEqual(v, (0., 0.))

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
