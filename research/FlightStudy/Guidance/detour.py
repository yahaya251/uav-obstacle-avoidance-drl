"""APF with a temporary local goal, only for the managed simulation experiment."""
import math
import approach

def local_goal(obs):
    """Rotate the attraction direction away from locally blocked angular intervals."""
    gx,gy=obs[36]*12.,obs[37]*12.
    distance=math.hypot(gx,gy)
    if distance<=.35:return obs
    bearing=math.atan2(gy,gx)
    ray=math.tau/36.
    prohibited=[]
    for j,s in enumerate(obs[:36]):
        r=6.*s
        if r>=min(distance+.30,3.):continue
        margin=min(.72,.73*r)
        angle=math.asin(margin/r)+ray/2 if r>0 else math.pi
        delta=(j*ray-bearing+math.pi)%math.tau-math.pi
        if delta<0:delta+=math.tau
        for wrap in (-math.tau,0.,math.tau):
            a=delta+wrap-angle;b=delta+wrap+angle
            if b>=0. and a<=math.tau:prohibited.append((a,b))
    turn=0.
    for a,b in sorted(prohibited):
        if turn<a:break
        if turn<=b:turn=b+1e-6
    if turn==0 or turn>=math.tau:return obs
    target=list(obs)
    target[36]=math.cos(bearing+turn)/12.
    target[37]=math.sin(bearing+turn)/12.
    return target

class Tracker(approach.Tracker):
    def __init__(self):
        super().__init__()
        self.redirects=0
    def step(self,method,obs,estimate,dt):
        if method!="APF-VG":raise ValueError("Use APF-VG only in the separate virtual-goal study")
        target=local_goal(obs)
        self.redirects+=int(target is not obs)
        return super().step("APF",target,estimate,dt)
