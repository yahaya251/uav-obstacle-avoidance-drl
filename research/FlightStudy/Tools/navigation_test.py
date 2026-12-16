"""Offline checks of arena geometry and the boundary between scoring and replay."""
from pathlib import Path
import json
import runpy
import sys
import tempfile
import types
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

STUDY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(STUDY / "Tools"), str(STUDY / "Guidance"),
                str(STUDY.parent / "CrossSim" / "Guest")]
import audit
import prepare
import replay
import orbit
from review_batch import aborted_start, failed_attach


class NavigationTests(unittest.TestCase):
    def test_attach_retry_requires_empty_flight_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            job = Path(tmp)
            c = job / "capture"
            c.mkdir()
            (c / "px4.log").write_text("ERROR [init] gz_bridge failed to start and attach to existing model")
            (c / "trace.csv").write_text("wall_s,sim_s,phase,px4_us\n")
            (c / "session.json").write_text(json.dumps({"type":"simulation-only"}))
            (c / "decisions.jsonl").touch()
            self.assertTrue(failed_attach(job))
            (c / "events.jsonl").write_text('{"event":"navigation"}\n')
            self.assertFalse(failed_attach(job))

    def test_retry_never_replaces_navigation(self):
        with tempfile.TemporaryDirectory() as tmp:
            job = Path(tmp)
            c = job / "capture"
            c.mkdir()
            (c / "result.json").write_text(json.dumps(dict(outcome="invalid",
                violations=["battery status"], landed=True, disarmed=True, decisions=0)))
            (c / "decisions.jsonl").touch()
            for extra in ([], ["navigation"], ["terminal"], ["navigation", "terminal"]):
                events = ["ready", *extra, "invalid_power", "landed_disarmed"]
                (c / "events.jsonl").write_text("\n".join(json.dumps(dict(event=e)) for e in events))
                self.assertEqual(aborted_start(job), not extra)
            (c / "decisions.jsonl").write_text('{"i":1}\n')
            self.assertFalse(aborted_start(job))

    def test_six_arenas(self):
        # Use the real generator and sensor registration without the Gazebo transport.
        bindings = types.ModuleType("gz.msgs10.contacts_pb2")
        bindings.Contacts = None
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, {bindings.__name__: bindings}):
            root = Path(tmp)
            (root / "capture").mkdir()
            (root / "worlds").mkdir()
            (root / "worlds/default.sdf").write_text(
                '<sdf><world><physics><real_time_factor/><real_time_update_rate/></physics>'
                '<model name="ground_plane"/></world></sdf>')
            for method, source in (("PPO", (STUDY / "Sim/harness.py").read_bytes()),
                                   ("APF-VG", prepare.inputs()["harness.py"])):
                script = root / "harness.py"
                script.write_bytes(source)
                for key in audit.ORDER:
                    (root / "case.json").write_text(json.dumps(dict(layout=key, method=method)))
                    generate = runpy.run_path(str(script))["world"]
                    generate.__globals__["ASSETS"] = root
                    generate()
                    world = ET.parse(root / "capture/world.sdf").find("world")
                    arena = world.find("model[@name='arenas']/link")
                    self.assertEqual(len(arena.findall("collision")), len(audit.BANK[key]["obstacles"])+5)
                    for axis, label in enumerate(("x", "y")):
                        for side, sign in enumerate((-1, 1)):
                            name = f"edge_{label}{side}"
                            wall = arena.find(f"collision[@name='{name}']")
                            center = list(map(float, wall.findtext("pose").split()))
                            size = list(map(float, wall.findtext("geometry/box/size").split()))
                            self.assertEqual(sign*center[axis]-size[axis]/2, 6)
                            self.assertGreaterEqual(size[axis], 2)
                            self.assertGreaterEqual(size[1-axis], 16)
                            self.assertLess(center[2]-size[2]/2, 0)
                            self.assertGreater(center[2]+size[2]/2, 3.8)
                            sensor = arena.find(f"sensor[@name='{name}_sensor']")
                            self.assertEqual(sensor.findtext("contact/collision"), name)

    def test_measured_navigation(self):
        replay.verify_fixtures()
        records = replay.unpack("flights")
        self.assertEqual(len(records), 34)
        for record in records:
            points = [pt for pt in record["trace"] if pt[-1] == "nav"]
            self.assertGreater(len(points), 1)
            self.assertAlmostEqual(points[-1][0], record["nav_s"], places=3)
        collision = next(r for r in records if r["outcome"] == "collision")
        clip = orbit.clip(dict(collision, integration_pass=False, disarm_s=None))
        self.assertIsNone(clip["disarm_s"])
        self.assertEqual(clip["outcome"], "collision")
        with self.assertRaises(AssertionError):
            orbit.clip(dict(collision, integration_pass=False, disarm_s=None, outcome="success"))

    def test_scoring_stops_at_collision(self):
        terminal = dict(outcome="collision", sim_s=30)
        rows = [dict(phase="land", sim_s=31.99)]
        stop = dict(reason="outside_arena", phase="land", sim_s=32)
        pose = dict(x=1, y=0, z=4, sim_s=32)
        log = "Simulation stopped at the arena boundary"
        audit.verify_post_contact_stop(stop, terminal, rows, [pose], log)
        for event, end, sample in [(stop, dict(terminal, outcome="success"), pose),
                                   (stop, terminal, dict(pose, z=1)),
                                   (dict(stop, phase="nav"), terminal, pose),
                                   (stop, dict(terminal, sim_s=33), pose)]:
            with self.assertRaises(ValueError):
                audit.verify_post_contact_stop(event, end, rows, [sample], log)


if __name__ == "__main__":
    unittest.main()
