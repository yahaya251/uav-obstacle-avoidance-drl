"""CPU tests of row isolation, common starts, scene order, terminal holds and logging."""
import contextlib
import io
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_core import Cycle, Recorder, PAIRS, SCHEDULE, check_left_right, ordered_layouts
from paired_demo import choose_actions, parse_args
from escape_protocol import SPLITS
from uav_nav.benchmark.experiment import FAMILIES, make_layout
from uav_isaac.geometry import PlanarGeometry


def row(step, path, goal, outcome=""):
    return {"steps": step, "path_length_m": path, "goal_distance_m": goal,
            "success": outcome == "success", "collision": outcome == "collision",
            "timeout": outcome == "timeout"}


class PairTests(unittest.TestCase):
    def setUp(self):
        self.cycle = Cycle(1, {"id": "fake", "start": (0, 0), "goal": (1, 0)}, 0.1, 2)
        self.first = ([(0.1, 0.0), (1.0, 0.0)], [row(1, 0.1, 0.9), row(1, 1.0, 0.0, "success")],
                      [False, True])
        self.second = ([(0.2, 0.0), (1.0, 0.0)], [row(2, 0.2, 0.8, "timeout"), {}], [True, True])

    def test_schedule_and_disjoint_seeds(self):
        self.assertEqual(len(SCHEDULE), 8)
        self.assertEqual({family for seed, family in SCHEDULE}, set(FAMILIES))
        used = {seed for seed, family in SCHEDULE}
        self.assertEqual(len(used), len(SCHEDULE))
        for start, length in SPLITS.values():
            self.assertFalse(used.intersection(range(start, start+length)))
        self.assertEqual(sum(family == "u_trap" for seed, family in SCHEDULE), 4)

    def test_common_start_and_perception(self):
        layouts = ordered_layouts(make_layout)
        geometry = PlanarGeometry(layouts, device="cpu")
        obs, _ = geometry.observe(geometry.start, torch.zeros_like(geometry.start))
        for left, right in PAIRS:
            self.assertEqual(layouts[left], layouts[right])
            self.assertTrue(torch.equal(obs[left], obs[right]))

    def test_unambiguous_camera(self):
        origins = [(13.2*(1.5-i//4), 13.2*(i%4-1.5), 0) for i in range(16)]
        check_left_right(origins)
        with self.assertRaises(ValueError):
            check_left_right(origins[::-1])

    def test_only_active_slots_infer(self):
        class Policy:
            def act(self, inp):
                self.seen = inp
                return inp[:, :2]
        policy = Policy()
        obs = torch.arange(16*40).reshape(16, 40).float()
        apf = lambda x: x[:, 2:4]
        a = choose_actions(obs, PAIRS[0], self.cycle, apf, policy)
        self.assertTrue(torch.equal(policy.seen, obs[0:1]))
        self.assertTrue(torch.equal(a[4], obs[4, 2:4]))
        self.assertTrue(torch.equal(a[0], obs[0, :2]))
        a[[4, 0]] = 0
        self.assertEqual(torch.count_nonzero(a), 0)
        self.cycle.accept(*self.first)
        held = choose_actions(obs, PAIRS[0], self.cycle, apf, None)
        self.assertEqual(torch.count_nonzero(held[0]), 0)

    def test_terminal_pose_and_counts(self):
        self.cycle.accept(*self.first)
        self.assertFalse(self.cycle.complete)
        self.cycle.accept(*self.second)
        self.assertTrue(self.cycle.complete)
        self.assertEqual(self.cycle.final["PPO"]["steps"], 1)
        self.assertEqual(len(self.cycle.trails["PPO"]), 2)
        self.assertEqual(self.cycle.final["APF"]["outcome"], "timeout")
        with self.assertRaises(RuntimeError):
            self.cycle.accept(*self.second)

    def test_hold_guard(self):
        self.cycle.accept(*self.first)
        self.second[0][1] = (0, 0)
        with self.assertRaisesRegex(RuntimeError, "terminal pose"):
            self.cycle.accept(*self.second)

    def test_trace_mismatch(self):
        self.first[1][1]["path_length_m"] = 0
        with self.assertRaisesRegex(RuntimeError, "trace"):
            self.cycle.accept(*self.first)

    def test_invalid_outcome(self):
        self.first[1][0]["success"] = True
        with self.assertRaisesRegex(RuntimeError, "outcome"):
            self.cycle.accept(*self.first)

    def test_no_premature_timeout(self):
        self.first[1][1] = row(1, 1, 0, "timeout")
        with self.assertRaisesRegex(RuntimeError, "horizon"):
            self.cycle.accept(*self.first)

    def test_recorder(self):
        with TemporaryDirectory() as name:
            root = Path(name)
            rec = Recorder(root)
            with self.assertRaises(RuntimeError):
                rec.reset(self.cycle, PAIRS[0], [(0, 0), (1, 0)])
            rec.reset(self.cycle, PAIRS[0], [(0, 0)]*2)
            for info in (self.first, self.second):
                for msg in self.cycle.accept(*info):
                    rec.emit(self.cycle, **msg)
            rec.finish(self.cycle)
            events = [json.loads(x)["event"] for x in (root / "events.jsonl").read_text().splitlines()]
            self.assertEqual(events, ["reset", "movement", "movement", "terminal", "terminal", "completed"])
            self.assertTrue(json.loads((root / "results.json").read_text())["last_completed"]["complete"])

    def test_bounded_headless(self):
        with TemporaryDirectory() as name:
            options = ["--checkpoint", __file__, "--output", name]
            self.assertEqual(parse_args(options).cycles, 0)
            self.assertEqual(parse_args(options + ["--headless"]).cycles, 1)
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse_args(options + ["--headless", "--cycles", "0"])
            Path(name, "keep").touch()
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse_args(options)


if __name__ == "__main__":
    unittest.main()
