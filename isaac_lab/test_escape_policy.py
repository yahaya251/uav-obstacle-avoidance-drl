"""CPU tests for isolation between training, scoring and prediction."""
import sys
from pathlib import Path
import math
import unittest
import numpy as np
import torch

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parent/"src")]
from escape_policy import EscapePolicy
from escape_train import demonstrations
from escape_protocol import layouts, exit_plane, exited, check_splits, SPLITS, SEEDS, METHODS
from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch


class Predictor:
    def predict(self,data,deterministic):
        if not deterministic:
            raise AssertionError("Stochastic evaluation")
        return data[:,36:38],None


class Controls(unittest.TestCase):
    def setUp(self):
        self.ctrl=object.__new__(EscapePolicy)
        self.ctrl.model=Predictor()
        self.ctrl.width=40
        self.ctrl.reset(2)

    def test_batch_isolation(self):
        x=torch.zeros((2,40))
        x[1,36]=1.
        self.assertTrue(torch.equal(self.ctrl.act(x),torch.tensor([[0.,0.],[1.,0.]])))

    def test_reset_mismatch(self):
        self.ctrl.reset(1)
        with self.assertRaises(ValueError):
            self.ctrl.act(torch.zeros((2,40)))

    def test_bad_scan(self):
        x=torch.zeros((2,40))
        x[0,3]=math.inf
        with self.assertRaises(ValueError):
            self.ctrl.act(x)

    def test_invalid_output(self):
        self.ctrl.model.predict=lambda *args,**kwargs:(np.zeros((1,1)),None)
        with self.assertRaises(ValueError):
            self.ctrl.act(torch.zeros((2,40)))

    def test_no_privileged_inputs(self):
        with self.assertRaises(ValueError):
            self.ctrl.act(torch.zeros((2,42)))

    def test_original_guard_inclusive(self):
        obs=torch.zeros((1,2))
        v,stop=limit_velocity_batch(obs+1,obs,torch.tensor([CONFIG.vehicle_radius+CONFIG.stop_margin]),.1)
        self.assertTrue(stop.item())
        self.assertEqual(v.norm(),0.)

    def test_split_disjoint(self):
        groups={name:layouts(name) for name in SPLITS}
        check_splits(groups)
        self.assertEqual(sum(len(v) for v in groups.values()),540)
        self.assertEqual(len(SEEDS),3)
        self.assertEqual(len(METHODS),10)
        groups["fresh"][0]=groups["train"][0]
        with self.assertRaises(ValueError):
            check_splits(groups)

    def test_teacher_rejects_holdout(self):
        for split in ("validation","variation","reference","fresh","stress"):
            with self.assertRaises(ValueError):
                demonstrations([layouts(split)[0]],"cpu")

    def test_training_shapes(self):
        bank=[layouts("train")[4],layouts("augmented")[0]]
        data,counts=demonstrations(bank,"cpu")
        self.assertEqual(data.shape[1],42)
        self.assertEqual(sum(counts.values()),len(data))
        self.assertTrue(torch.isfinite(data).all())
        self.assertLess(float(data[0,40]),0.)

    def test_gate_requires_outward_crossing(self):
        for row in layouts("stress")+layouts("fresh")[4::5]:
            plane=exit_plane(row)
            (x,y),(a,b),_=plane
            self.assertFalse(exited(plane,row["start"]))
            self.assertFalse(exited(plane,row["goal"]))
            self.assertTrue(exited(plane,(x+.51*a,y+.51*b)))
            self.assertFalse(exited(plane,(x+.49*a,y+.49*b)))

    def test_teacher_starts_valid(self):
        shapes=layouts("stress")+layouts("augmented")+layouts("variation")
        geometry=PlanarGeometry(shapes)
        self.assertTrue((geometry.clearance(geometry.start)>CONFIG.stop_margin).all())
        self.assertTrue((geometry.clearance(geometry.goal)>CONFIG.stop_margin).all())


if __name__=="__main__":
    torch.set_num_threads(1)
    unittest.main()
