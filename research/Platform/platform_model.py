"""Shared, simulation-only Qingyun-2 parameters and Mid-360 sampling model."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
SPEC = ROOT / "qingyun2.json"
SPEC_HASH = hashlib.sha256(SPEC.read_bytes()).hexdigest()
PROFILE = json.loads(SPEC.read_bytes())
AIR = PROFILE["airframe"]
LASER = PROFILE["lidar"]
LIO = PROFILE["point_lio"]
NAV = PROFILE["navigation"]
PROXY = PROFILE["proxy"]
LENGTH, WIDTH, HEIGHT = AIR["envelope_m"]
RADIUS = math.hypot(LENGTH, WIDTH) / 2
LIMIT = NAV["room_half_m"] - RADIUS
STOP = RADIUS + NAV["stop_margin_m"]
MAX_RANGE = LASER["range_by_reflectivity_m"][str(LASER["reflectivity_pct"])]
POINTS = LASER["points_s"] // LASER["driver_hz"]
DT = 1.0 / NAV["decision_hz"]
# The sensor profile is unchanged. These constants define the controller interface.
OBS_WIDTH = 76
HARD_STOP = RADIUS + .25
RETREAT_SPEED = .20
RETREAT_BUFFER = .07
NEAR_BAND = .03
DIRECTIONS = tuple((math.cos(i * math.tau / 36), math.sin(i * math.tau / 36)) for i in range(36))
OFFSET = AIR["wheelbase_m"] / math.sqrt(8)
# Body FLU. PX4 control allocation uses FRD, so the Y coordinate changes sign.
HUBS = [(sx * OFFSET, sy * OFFSET) for sx, sy in ((1, -1), (-1, 1), (1, 1), (-1, -1))]


def validate():
    lo, hi = AIR["battery_inclusive_kg"]
    if not (0 < lo <= AIR["sim_mass_kg"] <= hi < AIR["mtow_kg"]):
        raise ValueError("Invalid all-up mass")
    if (not (0 < PROXY["rotor_radius_m"] < OFFSET) or
            OFFSET + PROXY["rotor_radius_m"] > min(LENGTH, WIDTH) / 2):
        raise ValueError("Rotor extends outside the documented envelope")
    if not (0 < LASER["physical_min_m"] < LIO["blind_m"] < STOP
            < NAV["policy_range_m"] <= MAX_RANGE):
        raise ValueError("Invalid sensing thresholds")
    if LASER["azimuth_samples"] * LASER["elevation_samples"] * LASER["driver_hz"] != LASER["points_s"]:
        raise ValueError("Inconsistent ray budget")
    if not (NAV["sector_count"] == 36 and NAV["policy_range_m"] == 6
            and NAV["speed_m_s"] == 1 < AIR["configured_limit_m_s"]
            and NAV["position_scale_m"] == 12 and NAV["acceleration_m_s2"] == 1
            and NAV["height_agl_m"] == 1.5 and NAV["horizon_s"] == 24
            and LASER["driver_hz"] == 2 * NAV["decision_hz"] == 20
            and math.isclose(LIO["lidar_interval_s"], DT)):
        raise ValueError("This profile is incompatible with the frozen actor")
    if (LASER["mount"] != "up" or LASER["driver_xyz_m"] != [0, 0, 0]
            or LASER["horizontal_deg"] != 360 or LIO["extrinsic_R"] != [1,0,0,0,1,0,0,0,1]):
        raise ValueError("Only the registered up configuration is supported")
    if not all(math.isfinite(x) for x in LASER["driver_rpy_deg"] + LASER["sim_origin_body_m"]):
        raise ValueError("Invalid sensor pose")


validate()


def rotation(rpy_deg):
    """Driver order Rz(yaw) Ry(pitch) Rx(roll), column vectors."""
    x, y, z = np.deg2rad(rpy_deg)
    a, b, c = np.cos([x, y, z])
    d, e, f = np.sin([x, y, z])
    return np.array([[c*b, c*e*d-f*a, c*e*a+f*d],
                     [f*b, f*e*d+c*a, f*e*a-c*d], [-e, b*d, b*a]])


def directions(phase=0):
    """One synthetic 50 ms exposure, staggered by half a column on odd frames.

    No proprietary scan pattern is assumed. The LIO transform goes from the
    optical sensor to its IMU and is not a second body mount transform.
    """
    if phase not in (0, 1):
        raise ValueError("Unknown sample phase")
    n, m = LASER["azimuth_samples"], LASER["elevation_samples"]
    a = 2 * np.pi * (np.arange(n) + 0.25 + phase * 0.5) / n
    z = np.linspace(*np.deg2rad(LASER["vertical_deg"]), m)
    az, el = np.meshgrid(a, z)
    xyz = np.column_stack([(np.cos(el) * np.cos(az)).ravel(),
                           (np.cos(el) * np.sin(az)).ravel(), np.sin(el).ravel()])
    return xyz @ rotation(LASER["driver_rpy_deg"]).T


def project(points, sensor_offset):
    """Reduce finite ENU hits relative to the body centre. Keep the near alarm."""
    p = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    distance = np.linalg.norm(p - np.asarray(sensor_offset), axis=1)
    visible = (np.isfinite(p).all(axis=1) & (distance >= LASER["physical_min_m"])
               & (distance <= MAX_RANGE + 1e-5)
               & (np.abs(p[:, 2]) <= NAV["max_delta_z_m"]))
    xy = p[visible, :2]
    sector = np.floor(np.arctan2(xy[:, 1], xy[:, 0]) * (18 / np.pi) + 0.5).astype(int) % 36
    ranges = np.full(36, float(NAV["policy_range_m"]))
    near = distance[visible] < LIO["blind_m"]
    # Below the LIO cutoff use a stop sentinel, never an invented clear return.
    np.minimum.at(ranges, sector, np.where(near, 0.0, np.hypot(xy[:, 0], xy[:, 1])))
    return ranges, np.bincount(sector, minlength=36), int(near.sum())


def coverage(missing):
    """True return support, computed before clipping. Zero is never evidence of free space."""
    present = [1.] * 36
    for i in missing:
        if not isinstance(i, (int, np.integer)) or not 0 <= i < 36 or present[i] == 0:
            raise ValueError("Invalid absent sector")
        present[i] = 0.
    if not any(present):
        raise ValueError("Empty observation band")
    return present


def validate_observation(obs):
    if (len(obs) != OBS_WIDTH or not all(map(math.isfinite, obs))
            or any(not 0 <= r <= 1 for r in obs[:36]) or not any(obs[40:])
            or any(m not in (0, 1) or (not m and r != 1) for r, m in zip(obs[:36], obs[40:]))):
        raise ValueError("Expected 36 distances, goal, velocity and 36 binary return flags")


def retreat(obs, action, previous, dt):
    """Return None for normal control, zero for hold, or a bounded outward correction.

    Use only the scan and velocity. A near alarm is zero. Require the three
    sectors in the retreat cone to have returns and clearance. Every close
    return must be on the same side (at most 70 degrees from the nearest).
    """
    validate_observation(obs)
    if not 0 < dt <= .12 or not all(map(math.isfinite, (*action, *previous))):
        raise ValueError("Invalid motion sample")
    distances = [r * NAV["policy_range_m"] for r in obs[:36]]
    i = min(range(36), key=distances.__getitem__)
    if distances[i] > STOP:
        return None
    hold = (0., 0.)
    if distances[i] <= HARD_STOP or math.hypot(*action) <= 1e-8:
        return hold
    if any(not obs[40+j] or distances[j] < STOP + RETREAT_BUFFER
           for j in ((i+17) % 36, (i+18) % 36, (i+19) % 36)):
        return hold
    if any(r <= STOP + NEAR_BAND and 7 < (j-i) % 36 < 29 for j, r in enumerate(distances)):
        return hold
    x, y = DIRECTIONS[i]
    dv = dt * NAV["acceleration_m_s2"]
    along = -(previous[0]*x + previous[1]*y)
    lateral = previous[0]*y - previous[1]*x
    speed = min(RETREAT_SPEED, along + math.sqrt(max(0., dv*dv-lateral*lateral)))
    v = (-x*speed, -y*speed)
    return v if speed > 1e-6 and math.dist(v, previous) <= dv + 1e-7 else hold


def raycast(layout, position, attitude=(0, 0, 0), phase=0):
    """Independent NumPy reference for the bounded analytic Gazebo sensor."""
    rot = rotation(attitude)
    rays = directions(phase) @ rot.T
    offset = rot @ LASER["sim_origin_body_m"]
    origin = np.asarray(position) + offset
    if not np.isfinite(origin).all() or max(abs(origin[:2])) >= NAV["room_half_m"]:
        raise ValueError("Sensor outside the registered arena")
    with np.errstate(divide="ignore", invalid="ignore"):
        walls = (np.copysign(NAV["room_half_m"], rays[:, :2]) - origin[:2]) / rays[:, :2]
        t = np.min(np.where(walls >= 0, walls, np.inf), axis=1)
        t = np.where(origin[2] + t * rays[:, 2] <= NAV["wall_top_m"], t, np.inf)
        ground = -origin[2] / rays[:, 2]
        t = np.minimum(t, np.where(ground > 0, ground, np.inf))
        top = (NAV["post_height_m"] - origin[2]) / rays[:, 2]
        norm = (rays[:, :2] ** 2).sum(axis=1)
        for x, y, r in layout["obstacles"]:
            dx, dy = x - origin[0], y - origin[1]
            dot = rays[:, 0] * dx + rays[:, 1] * dy
            disc = dot * dot - norm * (dx*dx + dy*dy - r*r)
            hit = (dot - np.sqrt(np.maximum(disc, 0))) / norm
            z = origin[2] + hit * rays[:, 2]
            valid = (disc >= 0) & (hit >= 0) & (z <= NAV["post_height_m"]) & (z >= 0)
            t = np.minimum(t, np.where(valid, hit, np.inf))
            cap = (rays[:, 0] * top - dx)**2 + (rays[:, 1] * top - dy)**2
            t = np.minimum(t, np.where((top > 0) & (cap <= r*r), top, np.inf))
    keep = (t >= LASER["physical_min_m"]) & (t <= MAX_RANGE)
    return (rays[keep] * t[keep, None] + offset).astype(np.float32), offset


def command_params():
    """Whitelist only flight-model parameters for a new local PX4 SITL workdir."""
    battery = AIR["battery"]
    params = {"BAT1_N_CELLS": battery["cells"], "BAT1_CAPACITY": battery["capacity_mAh"],
              "SIM_BAT_DRAIN": battery["sim_drain_s"], "MPC_XY_VEL_MAX": AIR["configured_limit_m_s"],
              "MPC_VEL_MANUAL": AIR["configured_limit_m_s"]}
    for n, (x, y) in enumerate(HUBS):
        params[f"CA_ROTOR{n}_PX"] = round(x, 8)
        params[f"CA_ROTOR{n}_PY"] = round(-y, 8)
    return params
