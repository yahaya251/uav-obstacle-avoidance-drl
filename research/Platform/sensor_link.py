"""Read only the isolated Gazebo point cloud and test the frozen controllers."""

import ctypes
import hashlib
import math

import numpy as np

import approach
import controller
import frozen
from platform_model import NAV, POINTS, RADIUS, STOP, project, retreat, validate_observation


class Sensor:
    def __init__(self, reader, output):
        self.reader = reader
        reader.latest_cloud.argtypes = [ctypes.c_double, ctypes.POINTER(ctypes.c_double),
                                        ctypes.POINTER(ctypes.c_float), ctypes.c_int]
        reader.latest_cloud.restype = ctypes.c_int
        self.values = (ctypes.c_double * 11)()
        self.buf = (ctypes.c_float * (POINTS * 3))()
        self.previous = -1.0
        self.out = output

    def read(self, now, index):
        count = self.reader.latest_cloud(now, self.values, self.buf, POINTS)
        if count <= 0:
            raise RuntimeError("Missing Gazebo Mid-360 point cloud")
        t, phase, *rest = self.values
        if not -1e-7 <= now - t <= 0.15 or t <= self.previous:
            raise RuntimeError(f"Stale or repeated cloud at {now:.5f} s, stamp {t:.5f}")
        self.previous = t
        points = np.ctypeslib.as_array(self.buf)[:count * 3].reshape(-1, 3)
        if not np.isfinite(points).all():
            raise RuntimeError("Invalid sensor frame")
        ranges, counts, alarms = project(points, rest[-3:])
        if counts.sum() == 0:
            raise RuntimeError("Empty observation band")
        record = dict(stamp=t, phase=int(phase), origin=rest[:3], rpy_rad=rest[3:6],
                      offset=rest[6:9], points=count, band=int(counts.sum()),
                      near=alarms, missing=np.flatnonzero(counts == 0).tolist(),
                      sha256=hashlib.sha256(points).hexdigest())
        if index % 40 == 0:
            np.save(self.out / f"cloud-{index:03d}.npy", points, allow_pickle=False)
        return (ranges / NAV["policy_range_m"]).tolist(), record


def action(method, obs):
    validate_observation(obs)
    if method != "APF":
        return controller.action(method, obs)
    gx, gy = obs[36]*12, obs[37]*12
    d = math.hypot(gx, gy)
    if d <= NAV["goal_m"]:
        return 0., 0.
    x, y = gx/d, gy/d
    for sector, (u, v) in zip(obs[:36], approach.ANGLES):
        gap = max(.05, sector*NAV["policy_range_m"] - RADIUS)
        repulse = min(3., max(0., .06*(1/gap-1/1.5)/(gap*gap)))
        x -= repulse*u
        y -= repulse*v
    return frozen._unit(x, y)


class PlatformTracker:
    """Common approach filter plus the updated horizontal footprint."""

    def __init__(self):
        self.velocity = (0., 0.)
        self.ref = None
        self.projected = 0
        self.retreat_steps = 0
        self.max_delta = 0.

    def step(self, method, obs, estimate, dt):
        if method not in ("APF", "PPO") or not 0 < dt <= .25:
            raise ValueError("Invalid platform comparison")
        raw = action(method, obs)
        dt = min(dt, .12)
        correction = retreat(obs, raw, self.velocity, dt)
        guard = int(correction == (0., 0.))
        if correction is not None:
            self.ref = tuple(a+b*dt for a, b in zip(estimate, correction))
            self.velocity = correction
            self.retreat_steps += 1-guard
            return raw, self.velocity, self.ref, guard
        if self.ref is None:
            self.ref = tuple(estimate)
        init = frozen.limit(raw, self.velocity, obs[:40], dt)
        buffer = STOP + .07
        horizon = approach.HORIZON
        limits = [(x, y, max(0., (r*6-buffer)/horizon))
                  for (x, y), r in zip(approach.ANGLES, obs[:36]) if r*6 < buffer + horizon]
        v = approach.project(init, limits)
        trial = tuple(a+b*dt-c for a, b, c in zip(self.ref, v, estimate))
        delta = tuple(z*min(1., .30/max(math.hypot(*trial), 1e-9)) for z in trial)
        ref = approach.project(delta, limits, approach.LEAD)
        self.max_delta = max(self.max_delta, math.dist(init, v))
        self.projected += int(math.dist(init, v)>1e-7 or math.dist(delta, ref)>1e-7)
        self.velocity = v
        self.ref = tuple(a+b for a, b in zip(estimate, ref))
        return raw, v, self.ref, guard
