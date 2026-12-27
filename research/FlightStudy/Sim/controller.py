"""Physics adapter for the project-local PX4 simulator. No transport or ground-truth scoring."""
import hashlib, json, math
from pathlib import Path
from functools import lru_cache
import numpy as np
import frozen

HERE=Path(__file__).resolve().parent

@lru_cache(maxsize=1)
def actor():
    b=(HERE/"actor_v2.json").read_bytes()
    m=json.loads((HERE/"winner.json").read_bytes())
    if hashlib.sha256(b).hexdigest()!=m["actor_sha256"]:
        raise RuntimeError("Selected policy export changed")
    data=json.loads(b)
    if data["source_sha256"]!=m["model_sha256"] or data["seed"]!=m["seed"]:
        raise ValueError("Wrong checkpoint")
    net=[(np.asarray(l["weight"]),np.asarray(l["bias"])) for l in data["layers"]]
    width=data.get("input_width",40)
    if width not in (40,76) or width!=m.get("input_width",40):
        raise ValueError("Unknown or inconsistent observation schema")
    spec=((128,width,"tanh"),(128,128,"tanh"),(2,128,"clip"))
    for (a,b),layer,(rows,cols,act) in zip(net,data["layers"],spec,strict=True):
        if (a.shape!=(rows,cols) or b.shape!=(rows,) or layer["activation"]!=act
                or not np.isfinite(a).all() or not np.isfinite(b).all()):
            raise RuntimeError("Actor layer mismatch")
    return net


def action(method,obs):
    if method=="PPO-v1":
        return frozen.action("PPO",obs)
    if method=="APF":
        return frozen.action("APF",obs)
    if method!="PPO" or len(obs) not in (40,76) or not all(map(math.isfinite,obs)):
        raise ValueError("Invalid actor input")
    width=actor()[0][0].shape[1]
    if len(obs)<width:
        raise ValueError("Missing return support for selected policy")
    z=np.asarray(obs[:width])
    for i,(w,b) in enumerate(actor()):
        z=np.einsum("ij,j->i",w,z)+b
        if i<2: np.tanh(z,out=z)
    return tuple(float(max(-1.,min(x,1.))) for x in z)


class Tracker:
    def __init__(self):
        self.velocity=(0.,0.)
        self.ref=None

    def step(self,method,obs,estimate,dt):
        # Command slew uses the previous LIMITED reference. Reusing measured
        # speed at every tick would compound velocity lag in the physics model.
        raw=action(method,obs)
        guard=int(min(obs[:36])*6.<=.55)
        v=frozen.limit(raw,self.velocity,obs,min(dt,.12))
        if self.ref is None or guard:
            self.ref=tuple(estimate)
        self.velocity=v
        next_ref=tuple(x+y*min(dt,.12) for x,y in zip(self.ref,v))
        delta=math.dist(next_ref,estimate)
        self.ref=tuple(a+(b-a)*min(1.,.30/max(1e-9,delta)) for a,b in zip(estimate,next_ref))
        return raw,v,self.ref,guard
