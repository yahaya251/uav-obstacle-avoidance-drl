"""Deterministic, offline property checks for the exploratory simulation filter."""
from pathlib import Path
import sys,random,math
HERE=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(HERE/"Sim"),str(HERE.parent/"CrossSim/Policy")]
import approach as a
from frozen import observation
import controller
controller.HERE=HERE/"Fixtures"
rng=random.Random(20261215)
assert math.dist(a.project((.9,.4),[(1,0,.3)]),(.3,.4))<1e-12
for i in range(2500):
    pos=tuple(rng.uniform(-1.,1.) for _ in range(2))
    d=max(1.,math.hypot(*pos))
    scale=rng.choice([1.,a.LEAD])
    pos=tuple(x*scale/d for x in pos)
    limits=a.boundaries([rng.uniform(0.,1.) for _ in range(36)])
    out=a.project(pos,limits,scale)
    assert all(x*out[0]+y*out[1]<=c*scale+1e-8 for x,y,c in limits)
    assert math.hypot(*out)<=math.hypot(*pos)+1e-9
    rev=a.project(pos,limits[::-1],scale)
    assert math.dist(rev,out)<1e-8,(i,pos,out,rev,scale,[(round(x,2),round(y,2),round(z,2)) for x,y,z in limits])
    assert math.dist(out,a.project(out,limits,scale))<1e-9
print("2500 feasibility, norm, order and idempotence checks passed")
