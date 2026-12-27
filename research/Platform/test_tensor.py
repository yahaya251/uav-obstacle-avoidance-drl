"""Run in its own Python process with Torch. No Kit or display is required."""

from pathlib import Path
import math
import sys
import unittest

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from evaluate import LAB, STUDY, actors
from uav_isaac import use_qingyun
pm = use_qingyun()
from uav_isaac.geometry import PlanarGeometry, limit_velocity_batch
from escape_policy import EscapePolicy
from escape_protocol import stress_layout
from run import observations_valid
from cpu import frozen, sensor_link
from dropout_test import inject


class CoverageMath(unittest.TestCase):
    def setUp(self):
        self.layouts = list(frozen.load_layouts().values()) + [stress_layout(i) for i in
                                                             (20011, 20045, 20090, 20099, 12029, 91000, 91005, 91020)]
        self.geo = PlanarGeometry(self.layouts, dtype=torch.float64)
        self.pos = self.geo.start.clone()
        self.vel = torch.zeros_like(self.pos)
        self.obs, self.minimum = self.geo.observe(self.pos, self.vel)

    def test_support_including_motion(self):
        alt = pm.NAV["height_agl_m"] + pm.HEIGHT/2
        for offset in ((0.,0.), (-.071,.015), (.023,-.052)):
            pos = self.pos + self.pos.new_tensor(offset)
            exposure = self.geo.ranges(pos, with_support=True)
            data, _ = self.geo.observe(pos, self.vel, ranges=exposure)
            self.assertTrue(observations_valid(data, len(pos)))
            for row, xy, obs in zip(self.layouts, pos.tolist(), data.tolist()):
                distance, hits, _ = pm.project(*pm.raycast(row, [*xy, alt]))
                np.testing.assert_array_equal(hits > 0, obs[40:])
                np.testing.assert_allclose(distance/6, obs[:36], atol=1e-5)
            with self.assertRaises(ValueError):
                self.geo.observe(pos, self.vel, ranges=exposure[0])

    def test_actor_input_intervention_is_isolated(self):
        from actor_input import network_view
        scan = self.obs.clone()
        scan[:, 0], scan[:, 40] = 1., 0.
        original = scan.clone()
        self.assertIs(network_view(scan, False), scan)
        data = network_view(scan, True)
        self.assertTrue(torch.equal(data[:, :40], original[:, :40]))
        self.assertTrue(torch.all(data[:, 40:] == 1))
        self.assertTrue(torch.equal(scan, original))
        self.assertTrue(torch.any(data != scan))

    def test_invalid_support(self):
        bad = self.obs.clone()
        bad[:, 40:] = 0
        self.assertFalse(observations_valid(bad, len(bad)))
        v, stop = limit_velocity_batch(torch.ones_like(self.vel), self.vel, self.minimum, .1,
                                        bad, self.geo.sector_directions)
        self.assertTrue(stop.all())
        self.assertEqual(v.norm().item(), 0)
        bad = self.obs.clone()
        bad[0, 52] = .5
        self.assertFalse(observations_valid(bad, len(bad)))

    def test_near_cases_match_scalar(self):
        rng = np.random.default_rng(15)
        n = 1500
        flags = (rng.random((n,36)) > .12).astype(float)
        distances = np.where(flags, rng.uniform(.76, 6., (n,36)), 6.)
        for i in range(n):
            j = i%36
            distances[i,j] = rng.uniform(.56, .689)
            flags[i,j] = 1.
            if i%5 == 0:
                distances[i,(j+10)%36] = .7
                flags[i,(j+10)%36] = 1.
            if i%19 == 0:
                distances[i,j] = 0.
        batch = torch.tensor(np.column_stack([distances/6.,np.zeros((n,4)),flags]))
        previous = torch.tensor(rng.uniform(-.09,.09,(n,2)))
        action = torch.ones_like(previous)
        action[::13,:] = 0.
        for dt in (.075,.1,.12):
            v, stopped = limit_velocity_batch(action, previous, (batch[:,:36]*6).amin(dim=1),
                                               dt, batch, self.geo.sector_directions)
            ref = [pm.retreat(obs, a, old, dt) for obs,a,old in zip(batch.tolist(), action.tolist(), previous.tolist())]
            np.testing.assert_allclose(v.numpy(), np.array(ref), atol=1e-9)
            np.testing.assert_array_equal(stopped.numpy(), np.array([math.hypot(*a) == 0 for a in ref]))
            self.assertTrue((~stopped).any())
            self.assertLessEqual(float(v.norm(dim=1).max()), .200001)
            self.assertTrue(((v-previous).norm(dim=1)[~stopped] <= dt+1e-7).all())

    def test_actor_parity_and_no_fallback(self):
        for method, model in actors(HERE/"Fixtures").items():
            if model is None:
                continue
            policy = EscapePolicy(model, "cpu")
            policy.reset(len(self.layouts))
            sensor_link.controller.HERE = model.parent
            sensor_link.controller.actor.cache_clear()
            actions = policy.act(self.obs)
            golden = [sensor_link.action("PPO", row) for row in self.obs.tolist()]
            np.testing.assert_allclose(actions.numpy(), golden, atol=1e-5)
            if method == "PPO":
                with self.assertRaises(ValueError):
                    policy.act(self.obs[:,:40])
            else:
                self.assertTrue(torch.equal(policy.act(self.obs[:,:40]), actions))

    def test_faults_preserve_alarms(self):
        original = self.obs.clone()
        original[:,2], original[:,42] = 0., 1.
        rank = torch.rand((len(original),36), generator=torch.Generator().manual_seed(55))
        for mode in ("loss1","loss3","loss6","stuck3","false3"):
            out = inject(original, rank, mode)
            self.assertTrue(observations_valid(out, len(out)))
            self.assertTrue((out[:,2]==0.).all() and (out[:,42]==1.).all())
            self.assertTrue((out[:,36:40] == original[:,36:40]).all())


if __name__ == "__main__":
    torch.set_num_threads(1)
    unittest.main()
