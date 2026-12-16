"""Offline audit tests with temporary fixture data. No Isaac or policy inference."""
from hashlib import sha256
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_core import Cycle, PAIRS, Recorder, ordered_layouts, save_json
from paired_check import audit


def fixture(seed, family):
    return {"id": f"{family}-{seed}", "layout_seed": seed, "family": family,
            "start": (0.0, 0.0), "goal": (0.4, 0.0)}


class AuditTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.file = self.root / "test-fixture"
        self.file.write_bytes(b"mock")
        self.layouts = ordered_layouts(fixture)
        save_json(self.root / "layouts.json", self.layouts)
        self.manifest = {"status": "running", "headless": False, "period_s": .1, "horizon": 240,
                         "checkpoint_sha256": sha256(b"mock").hexdigest(), "source_sha256": {},
                         "left": "APF", "right": "PPO"}
        save_json(self.root / "manifest.json", self.manifest)
        self.rec = Recorder(self.root)
        self.add_cycle(1)

    def add_cycle(self, n):
        slots = PAIRS[(n - 1) % len(PAIRS)]
        cycle = Cycle(n, self.layouts[slots[0]], .1, 240)
        self.rec.reset(cycle, slots, [(0, 0)]*2)
        row = {"steps": 1, "success": True, "collision": False, "timeout": False,
               "path_length_m": .06, "goal_distance_m": .34}
        for msg in cycle.accept([(.06, 0)]*2, [row]*2, [True]*2):
            self.rec.emit(cycle, **msg)
        self.rec.finish(cycle)

    def test_live_partial(self):
        with (self.root / "events.jsonl").open("a") as events:
            events.write('{"event":"reset","cycle":2')
        self.assertEqual(audit(self.root, self.file, 1)["verified_pairs"], 1)

    def test_repeat_is_not_new_layout(self):
        for i in range(2, 10):
            self.add_cycle(i)
        summary = audit(self.root, self.file, 9)
        self.assertEqual(summary["verified_pairs"], 9)
        self.assertEqual(summary["distinct_layouts"], 8)

    def test_missing_motion(self):
        path = self.root / "events.jsonl"
        lines = path.read_text().splitlines()
        path.write_text("\n".join([lines[0]] + lines[2:]) + "\n")
        with self.assertRaisesRegex(ValueError, "must move"):
            audit(self.root, self.file, 1)

    def test_bounded_shortfall(self):
        self.manifest.update(status="completed", completed_cycles=1, requested_cycles=8)
        save_json(self.root / "manifest.json", self.manifest)
        with self.assertRaisesRegex(ValueError, "bounded run"):
            audit(self.root, self.file, 1)

    def test_checkpoint_mismatch(self):
        self.file.write_bytes(b"other")
        with self.assertRaisesRegex(ValueError, "archive"):
            audit(self.root, self.file, 1)

    def test_invalid_trace(self):
        p = self.root / "results.json"
        result = json.loads(p.read_text())
        result["trajectories"]["PPO"][1][0] = 3
        save_json(p, result)
        with self.assertRaisesRegex(ValueError, "trajectory"):
            audit(self.root, self.file, 1)


if __name__ == "__main__":
    unittest.main()
