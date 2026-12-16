"""Portable contracts for the simulator checkout. No guest, network or GPU."""
from pathlib import Path
from collections import Counter
import gzip
import hashlib
import json
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "research" / "FlightStudy"
FIX = APP / "Fixtures"


def load(name):
    raw = (FIX / name).read_bytes()
    return json.loads(gzip.decompress(raw) if name.endswith(".gz") else raw)


class FlightRelease(unittest.TestCase):
    def test_export_integrity(self):
        manifest = load("manifest.json")
        self.assertTrue(manifest["replay_only"])
        for name, digest in manifest["files"].items():
            self.assertEqual(Path(name).name, name)
            self.assertEqual(hashlib.sha256((FIX / name).read_bytes()).hexdigest(), digest)
        actor, winner = load("actor_v2.json"), load("winner.json")
        self.assertEqual(winner["actor_sha256"], manifest["files"]["actor_v2.json"])
        self.assertEqual(winner["model_sha256"], actor["source_sha256"])
        self.assertEqual(winner["seed"], actor["seed"])
        self.assertEqual(set(actor), {"seed","source_sha256","layers"})

    def test_test_and_holdout_matrices(self):
        seen = set()
        for name, count, methods in (("scene",106,3), ("holdout",180,4)):
            groups = load(name + "-layouts.json.gz")
            ids = {row["id"] for rows in groups.values() for row in rows}
            self.assertEqual(len(ids), count)
            self.assertFalse(seen & ids)
            seen.update(ids)
            traces = load(name + ".json.gz")
            self.assertEqual(Counter(row["layout_id"] for row in traces), {i: methods for i in ids})
            self.assertEqual(len({(r["layout_id"],r["controller"]) for r in traces}), len(traces))
            for row in traces:
                self.assertEqual(len(row["path"]), row["steps"] + 1)
                self.assertEqual(sum(row[k] for k in ("success","collision","timeout")), 1)
                if row["timeout"]:
                    self.assertEqual(row["steps"], 240)

    def test_simulation_only_replay(self):
        rows = load("flights.json.gz")
        expected = {"registered":14, "transfer":14, "guidance":6}
        self.assertEqual(Counter(f["profile"] for f in rows), expected)
        self.assertEqual(len({(f["profile"],f["method"],f["layout"]) for f in rows}),len(rows))
        for f in rows:
            self.assertNotIn("files", f)
            self.assertNotIn("case_path", f)
            self.assertLess(f["trace"][0][0],0)
            self.assertGreater(f["trace"][-1][0], f["nav_s"])
            self.assertIn(f["outcome"], ("success","collision","timeout"))
            self.assertGreater(f["power_count"],0)
        self.assertEqual(sum(not f["integration_pass"] for f in rows), 1)
        self.assertEqual(sum(f["outcome"] == "timeout" for f in rows), 3)

    def test_release_pins_match_checkout(self):
        trainer = (ROOT / "isaac_lab/escape_train.py").read_bytes()
        teacher = (APP / "Policy/train.py").read_bytes()
        self.assertIn(hashlib.sha256(trainer).hexdigest().encode(), teacher)
        ablation = (APP / "Ablation/fit.py").read_bytes()
        for data in (trainer, teacher):
            self.assertIn(hashlib.sha256(data).hexdigest().encode(), ablation)
        for folder in ("Ablation","Guidance","Replication"):
            self.assertTrue(json.loads((APP / folder / "Plan.json").read_bytes()))

    def test_baseline_and_mac_bridge(self):
        for script in (APP.parent/"CrossSim/Policy/test_frozen.py", ROOT/"setup/macos/test_bridge.py"):
            result = subprocess.run([sys.executable, "-B", "-I", str(script)], cwd=ROOT,
                                    capture_output=True, text=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
