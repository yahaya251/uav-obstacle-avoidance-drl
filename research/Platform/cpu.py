"""Deterministic Qingyun-2 fixed-height reference. No middleware or Kit import."""

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
STUDY = HERE.parent / "FlightStudy"
sys.path[:0] = [str(HERE), str(STUDY / "Sim"), str(HERE.parent / "CrossSim/Policy")]

import controller
import frozen
from evaluate import actors
import platform_model as pm
import sensor_link


def segment_gap(layout, p, q):
    delta = q - p
    dd = max(1e-12, float(delta @ delta))
    gaps = [pm.LIMIT - max(np.abs(p).max(), np.abs(q).max())]
    for x, y, r in layout["obstacles"]:
        v = np.asarray([x, y]) - p
        t = min(1., max(0., float(delta @ v) / dd))
        gaps.append(math.hypot(*(v - delta * t)) - r - pm.RADIUS)
    return float(min(gaps))


def episode(layout, name, model, *, allow_retreat=True):
    if model:
        controller.HERE = model.parent
        controller.actor.cache_clear()
    p = np.array(layout["start"], dtype=float)
    v = np.zeros(2)
    goal = np.array(layout["goal"], dtype=float)
    history = [p.tolist()]
    guard, missing, blind, length, frames = 0, 0, 0, 0., 0
    retreats = capped = 0
    nearest = segment_gap(layout, p, p)
    outcome = "timeout"
    horizon = round(pm.NAV["horizon_s"] / pm.DT)
    for step in range(1, horizon+1):
        altitude = pm.NAV["height_agl_m"] + pm.HEIGHT / 2
        ranges, counts, alarms = pm.project(*pm.raycast(layout, [*p, altitude]))
        if not counts.sum():
            raise ValueError("Invalid height band")
        missing += int(np.count_nonzero(counts == 0))
        capped += int(np.count_nonzero((counts > 0) & (ranges == pm.NAV["policy_range_m"])))
        blind += alarms
        frames += 1
        obs = [*(ranges / pm.NAV["policy_range_m"]), *((goal-p)/pm.NAV["position_scale_m"]), *v, *(counts > 0).astype(float)]
        raw = sensor_link.action("PPO" if model else "APF", obs)
        correction = pm.retreat(obs, raw, v, pm.DT)
        if not allow_retreat and correction is not None:
            correction = (0., 0.)
        stopped = correction == (0., 0.)
        retreats += int(correction is not None and not stopped)
        v = np.array(correction if correction is not None else frozen.limit(raw, v, obs[:40], pm.DT))
        guard += int(stopped)
        q = p + pm.DT * v
        nearest = min(nearest, segment_gap(layout, p, q))
        length += math.dist(p, q)
        p = q
        history.append(p.tolist())
        if nearest <= 0:
            outcome = "collision"
            break
        if math.dist(p, goal) <= pm.NAV["goal_m"]:
            outcome = "success"
            break
    return dict(layout=layout["id"], method=name, outcome=outcome, steps=len(history)-1,
                goal_m=math.dist(p, goal), path_m=length, min_clearance_m=nearest, guard_steps=guard,
                retreat_steps=retreats, capped_returns=capped,
                missing_sectors=missing, blind_hits=blind, computed_exposures=frames, path=history)


def evaluate(study):
    policies = actors(study)
    layouts = frozen.load_layouts()
    rows = []
    for key, layout in layouts.items():
        for method, actor in policies.items():
            row = episode(layout, method, actor)
            print(f"{key:<24} {method:<12} {row['outcome']:<10} {row['steps']*pm.DT:4.1f} s", flush=True)
            rows.append(row)
    return dict(platform_sha256=pm.SPEC_HASH, scope="CPU fixed-height reference", episodes=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=HERE / "Fixtures")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    record = evaluate(args.study.resolve())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="ascii") as target:
        json.dump(record, target, separators=(",", ":"), allow_nan=False)
