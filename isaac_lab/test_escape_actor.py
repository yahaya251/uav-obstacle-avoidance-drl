"""Portable inference and paired layouts. These CPU tests need no Isaac or SB3."""
from hashlib import sha256
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import torch

LAB = Path(__file__).resolve().parent
STUDY = LAB.parent / "research/FlightStudy"
FIXTURES = STUDY / "Fixtures"
sys.path[:0] = [str(LAB), str(LAB.parent / "src"), str(STUDY / "Policy"),
                str(STUDY / "Sim"), str(STUDY.parent / "CrossSim/Policy")]
import controller
import demo
import frozen
from escape_actor import reference_actor, selected_actor
from escape_policy import EscapePolicy
from paired_core import PAIRS, SCHEDULE
from uav_nav.benchmark.experiment import make_layout


class PortablePolicyTests(unittest.TestCase):
    def test_schedule_is_local_to_flight_demo(self):
        layouts = demo.setup(make_layout)
        self.assertEqual(len(PAIRS), len(SCHEDULE))
        self.assertEqual(len(layouts), 16)
        self.assertEqual(len(demo.SLOTS), 6)
        self.assertEqual([layouts[a]["id"] for a, _ in demo.SLOTS], list(demo.ORDER))
        self.assertTrue(all(layouts[a] == layouts[b] for a, b in demo.SLOTS))

    def test_portable_actors_match_independent_numpy_controllers(self):
        winner, file = selected_actor(FIXTURES)
        self.assertEqual(winner["actor_sha256"], sha256(file.read_bytes()).hexdigest())
        observations = [frozen.observation(row, row["start"], (0.0, 0.0)) for row in demo.BANK.values()]
        random_batch = torch.rand((32, 40), generator=torch.Generator().manual_seed(19))
        random_batch[:, 36:] = 2 * random_batch[:, 36:] - 1
        observations.extend(random_batch.tolist())
        inputs = torch.tensor(observations, dtype=torch.float32)
        before = controller.HERE
        self.addCleanup(setattr, controller, "HERE", before)
        controller.actor.cache_clear()
        self.addCleanup(controller.actor.cache_clear)
        controller.HERE = FIXTURES
        for method, path in (("PPO-v1", reference_actor()), ("PPO", file)):
            with self.subTest(controller=method):
                policy = EscapePolicy(path, "cpu")
                policy.reset(len(inputs))
                reduced = torch.tensor([controller.action(method, row) for row in inputs.tolist()])
                torch.testing.assert_close(policy.act(inputs), reduced, rtol=0, atol=1e-5)
                policy.reset(1)
                torch.testing.assert_close(policy.act(inputs[:1]), reduced[:1], rtol=0, atol=1e-5)

    def test_corrupt_export_and_archive_are_rejected(self):
        winner, file = selected_actor(FIXTURES)
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            actor = folder / file.name
            receipt = folder / "winner.json"
            receipt.write_text(json.dumps(winner))
            actor.write_bytes(file.read_bytes() + b" ")
            with self.assertRaisesRegex(ValueError, "Changed simulator input"):
                selected_actor(folder)
            actor.write_bytes(file.read_bytes())
            self.assertEqual(selected_actor(folder)[1], actor)
            receipt.write_text(json.dumps({**winner, "model_sha256": "0" * 64}))
            with self.assertRaisesRegex(ValueError, "selection"):
                selected_actor(folder)
            receipt.write_text(json.dumps(winner))
            archive = folder / f"seed{winner['seed']}" / "ppo.zip"
            archive.parent.mkdir()
            archive.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "archive"):
                selected_actor(folder)

    def test_malformed_layer_rejected(self):
        data = json.loads(reference_actor().read_bytes())
        data["layers"][0]["activation"] = "unexpected"
        with TemporaryDirectory() as tmp:
            actor = Path(tmp) / "bad.json"
            actor.write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError, "activation"):
                EscapePolicy(actor, "cpu")


if __name__ == "__main__":
    torch.set_num_threads(1)
    unittest.main()
