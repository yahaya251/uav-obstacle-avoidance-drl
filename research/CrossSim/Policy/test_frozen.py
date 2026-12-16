"""Local-only checks for the simulation adapter. Python standard library supported."""
from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parent))
import frozen as f


class FrozenPolicyTests(unittest.TestCase):
    def setUp(self):
        self.bank=f.load_layouts()
        self.empty=self.bank["open-50000"]
        self.u=self.bank["u_trap-50004"]

    def test_01_axial_wall_distance(self):
        for x,y in [(-3.,.4),(2.,-1.),(0.,0.),(2.5,3.)]:
            obs=f.observation(self.empty,(x,y),(0.,0.))
            self.assertEqual(len(obs),40)
            self.assertTrue(all(0<=v<=1 for v in obs[:36]))
            for k,dist in zip((0,9,18,27),(6-x,6-y,6+x,6+y)):
                self.assertAlmostEqual(obs[k],min(1.,dist/6),places=10)

    def test_02_analytic_circle_at_wrap_boundary(self):
        layout={**self.empty,"obstacles":[(-2.,0.,.4)]}
        obs=f.observation(layout,(0.,0.),(0.,0.))
        self.assertAlmostEqual(obs[18],1.6/6,places=10)

    def test_03_inside_obstacle(self):
        layout={**self.empty,"obstacles":[(0.,0.,1.)]}
        obs=f.observation(layout,(0.,0.),(0.,0.))
        self.assertEqual(obs[:36],[0.]*36)
        self.assertEqual(f.limit((1.,1.),(1.,0.),obs),(0.,0.))

    def test_04_axes_and_speed(self):
        obs=f.observation(self.empty,(1.,.25),(.33,-.78))
        self.assertAlmostEqual(obs[36],(self.empty["goal"][0]-1.)/12.)
        self.assertAlmostEqual(obs[37],(self.empty["goal"][1]-.25)/12.)
        self.assertEqual(obs[-2:],[.33,-.78])

    def test_05_first_action(self):
        obs=f.observation(self.u,self.u["start"],(0.,0.))
        for name,expected in (("APF",(.928629,.371009)),("PPO",(-.985682,.043572))):
            self.assertLess(math.dist(f.action(name,obs),expected),1.e-5)

    def test_06_stop_limit_inclusive(self):
        obs=[1.]*36+[0.]*4
        obs[0]=.55/6.
        self.assertEqual(f.limit((1.,0.),(.8,0.),obs),(0.,0.))
        obs[0]=.551/6.
        self.assertEqual(f.limit((1.,0.),(0.,0.),obs),(.1,0.))

    def test_07_speed_acceleration(self):
        obs=[1.]*36+[0.]*4
        self.assertAlmostEqual(math.hypot(*f.limit((1.,1.),(0.,0.),obs)),.1)
        self.assertAlmostEqual(math.hypot(*f.limit((1.,1.),(1.,1.),obs)),1.)

    def test_08_bad_measurements(self):
        with self.assertRaises(ValueError):
            f.observation(self.empty,(6.,0.),(0.,0.))
        with self.assertRaises(ValueError):
            f.observation(self.empty,(0.,0.),(float("nan"),0.))
        with self.assertRaises(ValueError):
            f.action("PPO",[0.]*39)

    def test_09_no_unsupported_policy(self):
        with self.assertRaises(ValueError):
            f.action("BC",[0.]*40)
        with self.assertRaises(ValueError):
            f.limit((1.,0.),(0.,0.),[1.]*40,0.)

    def test_10_impossible_measurements(self):
        obs=[.5]*40
        obs[18]=-1.
        with self.assertRaises(ValueError):
            f.action("APF",obs)
        obs[18]=float("nan")
        self.assertEqual(f.limit((1.,0.),(.5,0.),obs),(0.,0.))

    def test_11_velocity_preserved(self):
        obs=f.observation(self.empty,(0.,0.),(-1.03,1.05))
        self.assertEqual(obs[-2:],[-1.03,1.05])

    def test_12_no_memory(self):
        a=f.observation(self.u,self.u["start"],(0.,0.))
        result=f.action("PPO",a)
        f.action("PPO",f.observation(self.empty,self.empty["start"],(0.,0.)))
        self.assertEqual(f.action("PPO",a),result)


if __name__=="__main__":
    unittest.main()
