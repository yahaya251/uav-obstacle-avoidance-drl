"""Frozen 40D navigation interface for a local Gazebo simulation. No flight transport.

Coordinates and velocities are horizontal ENU in the selected layout's frame.
The simulator supplies the measured state. The policy never receives layout IDs.
"""
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path

try:
    import numpy as np
except ImportError:
    np = None

_HERE = Path(__file__).resolve().parent
_ACTOR_SHA = "43413b9bbf4319137caf0a8b7885e466fdb4c0dff906f884f8fe8abc8848378f"
_LAYOUT_SHA = "fa41e3e391b7b3d67f55fe8cf0305ca133177c8e6bdae1a8a5d3d4f687f3121b"
_SOURCE = "20178381a8d512313242c880c2f07ef2263ed0cd54624fb104f5623db3c03666"
_ANGLES = tuple(-math.pi + i*(math.tau / 720) for i in range(720))
_BINS = tuple(int(math.floor(((a + math.pi / 36) % math.tau)*36/math.tau)) % 36 for a in _ANGLES)
_X = tuple(map(math.cos, _ANGLES))
_Y = tuple(map(math.sin, _ANGLES))
_DIRECTIONS = tuple((math.cos(i*math.tau/36), math.sin(i*math.tau/36)) for i in range(36))
if np is not None:
    _WX, _WY = np.asarray(_X), np.asarray(_Y)
    _INVX = np.divide(1., _WX, where=np.abs(_WX)>1e-12, out=np.copysign(np.inf, _WX))
    _INVY = np.divide(1., _WY, where=np.abs(_WY)>1e-12, out=np.copysign(np.inf, _WY))
    _SIDS = np.asarray(_BINS)
    _SE = np.copysign(6., _WX)
    _SN = np.copysign(6., _WY)


def _read(name, digest):
    raw = (_HERE / name).read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError("Unexpected file hash: " + name)
    return json.loads(raw)


def load_layouts():
    return _read("layouts.json", _LAYOUT_SHA)


@lru_cache(maxsize=1)
def _actor():
    data = _read("actor.json", _ACTOR_SHA)
    if data["source_sha256"] != _SOURCE or data["seed"] != 7:
        raise ValueError("Wrong checkpoint")
    result = []
    for layer in data["layers"]:
        weight, bias = layer["weight"], layer["bias"]
        if np is not None:
            weight, bias = np.asarray(weight), np.asarray(bias)
        result.append((weight, bias))
    return result


def _clip(x):
    return max(-1., min(1., x))


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


_dot = getattr(math, "sumprod", _dot)


def _ppo(obs):
    if np is None:
        x = obs
        for i, (weight, bias) in enumerate(_actor()):
            activation = math.tanh if i < 2 else _clip
            x = [activation(_dot(row, x)+b) for row,b in zip(weight,bias)]
        return tuple(x)
    x = np.asarray(obs, dtype=np.float64)
    for i, (weight, bias) in enumerate(_actor()):
        # einsum avoids threaded BLAS startup for a single emulated CPU stream.
        x = np.einsum("ij,j->i", weight, x) + bias
        if i < 2:
            np.tanh(x, out=x)
    return _clip(float(x[0])), _clip(float(x[1]))


@lru_cache(maxsize=64)
def _circles(obstacles):
    xy = np.asarray(obstacles)
    return xy[:,0:1], xy[:,1:2], xy[:,2:3]**2


def _ranges_numpy(layout, x, y):
    east = (_SE-x)*_INVX
    north = (_SN-y)*_INVY
    ranges = np.minimum(east, north)
    obstacles = layout["obstacles"]
    if obstacles:
        cx, cy, rr = _circles(tuple(map(tuple, obstacles)))
        dx, dy = x-cx, y-cy
        radial = dx*dx+dy*dy-rr
        if np.any(radial <= 0.):
            return [0.]*36
        proj = dx*_WX + dy*_WY
        discriminant = proj*proj-radial
        near = -proj-np.sqrt(np.maximum(0., discriminant))
        near[(discriminant < 0.) | (near < 0.)] = np.inf
        ranges = np.minimum(ranges, np.min(near, axis=0))
    sectors = np.full(36, 6.)
    np.minimum.at(sectors, _SIDS, ranges)
    return (sectors / 6.).tolist()


def _ranges_std(layout, x, y):
    ranges = [6.]*36
    for rx, ry, sector in zip(_X, _Y, _BINS):
        if abs(rx)>1e-12:
            d = ((6. if rx>0 else -6.)-x)/rx
            if d<ranges[sector]:
                ranges[sector]=d
        if abs(ry)>1e-12:
            d = ((6. if ry>0 else -6.)-y)/ry
            if d<ranges[sector]:
                ranges[sector]=d
    for cx, cy, radius in layout["obstacles"]:
        dx, dy = cx-x, cy-y
        radial = dx*dx+dy*dy-radius*radius
        if radial<=0.:
            return [0.]*36
        # Iterate only rays inside a conservative angular window for each circle.
        # Still compute the exact discriminant for every included ray.
        center = (math.atan2(dy,dx)+math.pi)*(720/math.tau)
        span = math.atan2(radius, math.sqrt(radial))*(720/math.tau)
        for i in range(math.floor(center-span),math.ceil(center+span)+1):
            j = i%720
            proj = dx*_X[j]+dy*_Y[j]
            disc = proj*proj-radial
            if disc>=0.:
                d = proj-math.sqrt(disc)
                sector = _BINS[j]
                if 0.<=d<ranges[sector]:
                    ranges[sector]=d
    return [v/6. for v in ranges]


def observation(layout, xy, velocity):
    """Analytical 720-ray planar scan, relative goal and measured ENU velocity."""
    x, y = map(float, xy)
    vx, vy = map(float, velocity)
    gx, gy = map(float, layout["goal"])
    if not all(map(math.isfinite, (x,y,vx,vy,gx,gy))) or max(abs(x),abs(y)) >= 6.:
        raise ValueError("Expected a finite state inside the 12 m square")
    sectors = (_ranges_numpy if np is not None else _ranges_std)(layout,x,y)
    return sectors+[_clip((gx-x)/12.),_clip((gy-y)/12.),vx,vy]


def _unit(x,y):
    n = max(1.,math.hypot(x,y))
    return x/n,y/n


def action(method, obs):
    """Return the deterministic pre-limiter APF or PPO action from a 40D state."""
    if len(obs)!=40 or not all(map(math.isfinite,obs)) or min(obs[:36])<0. or max(obs[:36])>1.:
        raise ValueError("Invalid observation")
    if method in ("PPO","PPO-7"):
        return _ppo(obs)
    if method!="APF":
        raise ValueError("Choose APF or PPO")
    gx, gy = obs[36]*12., obs[37]*12.
    distance = math.hypot(gx,gy)
    if distance<=.35:
        return 0.,0.
    ax,ay = gx/distance,gy/distance
    for sector,(ux,uy) in zip(obs[:36],_DIRECTIONS):
        clearance = max(.05, sector*6.-.2)
        repulsion = min(3.,max(0.,.06*(1./clearance-1./1.5)/(clearance*clearance)))
        ax-=repulsion*ux
        ay-=repulsion*uy
    return _unit(ax,ay)


def limit(action, previous, obs, dt=.1):
    """Project the requested velocity using the Isaac benchmark's shared limits."""
    if not math.isfinite(dt) or dt<=0:
        raise ValueError("Expected a positive finite update period")
    ax, ay = action
    vx, vy = previous
    if len(obs)!=40 or not all(map(math.isfinite,(ax,ay,vx,vy,*obs))) or min(obs[:36])*6.<=.55:
        return 0.,0.
    tx,ty = _unit(_clip(ax), _clip(ay))
    px,py = _unit(vx,vy)
    dx,dy = tx-px,ty-py
    scale = dt / max(dt,math.hypot(dx,dy))
    return px+scale*dx,py+scale*dy
