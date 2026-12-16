"""Experimental approach-speed filter for the local X500 simulator.

There is no policy selection or transport in this file. The common transfer
test changes only the final reference projection. It is separate from the
registered comparison. Ideal planar sector minima cannot certify separation.
"""
import math
from controller import action
import frozen

ANGLES=tuple((math.cos(i*math.tau/36),math.sin(i*math.tau/36)) for i in range(36))
BUFFER=.62
HORIZON=1.40
LEAD=.22

def boundaries(obs):
    return [(x,y,max(0.,(r*6.-BUFFER)/HORIZON)) for (x,y),r in zip(ANGLES,obs[:36])
            if r*6.<BUFFER+HORIZON]

def project(point,limits,scale=1.):
    """Project onto a 2D intersection by testing the interval on each boundary."""
    x,y=point
    if all(a*x+b*y<=c*scale+1e-11 for a,b,c in limits):return point
    best=(0.,0.)
    d=x*x+y*y
    for a,b,c in limits:
        # A boundary point is c*scale*(a,b) + t*(-b,a). Intersect with
        # every other half-plane. Opposing normals may collapse an interval.
        i,j=c*scale*a,c*scale*b
        lo,hi=-2.,2.
        for u,v,k in limits:
            gap=k*scale-u*i-v*j
            slope=a*v-b*u
            if abs(slope)<1e-12:
                if gap < -1e-10:lo,hi=1.,0.
            elif slope>0:hi=min(hi,gap/slope)
            else:lo=max(lo,gap/slope)
            if hi<lo-1e-10:break
        if hi<lo-1e-10:continue
        t=min(hi,max(lo,a*y-b*x))
        q,r=i-t*b,j+t*a
        ds=(q-x)**2+(r-y)**2
        if ds<d:best,d=(q,r),ds
    return best

class Tracker:
    def __init__(self):
        self.velocity=(0.,0.)
        self.ref=None
        self.projected=0
        self.max_delta=0.
    def step(self,method,obs,estimate,dt):
        raw=action(method,obs)
        guard=int(min(obs[:36])*6.<=.55)
        init=frozen.limit(raw,self.velocity,obs,min(dt,.12))
        limits=boundaries(obs)
        v=project(init,limits)
        if self.ref is None or guard:self.ref=tuple(estimate)
        trial=tuple(a+b*min(dt,.12)-c for a,b,c in zip(self.ref,v,estimate))
        size=math.hypot(*trial)
        delta=tuple(z*min(1.,.30/max(size,1e-9)) for z in trial)
        ref=project(delta,limits,LEAD)
        self.max_delta=max(self.max_delta,math.dist(init,v))
        self.projected+=int(math.dist(init,v)>1e-7 or math.dist(delta,ref)>1e-7)
        self.velocity=v
        self.ref=tuple(a+b for a,b in zip(estimate,ref))
        return raw,v,self.ref,guard
