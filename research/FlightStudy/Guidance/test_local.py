"""Smoke tests for a proposed virtual attraction point. No flight transport or PX4 scores."""
import json,math,sys
from pathlib import Path
here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent/"Sim"),str(here.parents[1]/"CrossSim/Policy")]
import frozen,detour
def run(l,lag):
    track=detour.Tracker()
    t=.1
    x=l["start"]
    v=(0,0)
    best=6.
    for i in range(240):
        obs=frozen.observation(l,x,v)
        best=min(best,min(obs[:36])*6.)
        raw,cmd,ref,guard=track.step("APF-VG",obs,x,t)
        assert math.hypot(*cmd)<=1.000001 and math.dist(x,ref)<=.30001
        if lag:
            goal=[c+1.2*(p-a) for c,p,a in zip(cmd,ref,x)]
            v=tuple(a+(b-a)*min(1,t/lag) for a,b in zip(v,goal))
        else:v=cmd
        x=tuple(a+b*t for a,b in zip(x,v))
        if math.dist(x,l["goal"])<.35:break
    ok=math.dist(x,l["goal"])<.35
    return ok,i+1,round(best,3),track.redirects,list(map(lambda a:round(a,2),x))
if __name__=="__main__":
    for lag in (0,.22,.42):
        print("Simplified tracking lag",lag)
        for name,l in frozen.load_layouts().items():print(name,*run(l,lag))
