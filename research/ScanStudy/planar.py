"""Synthetic CPU closed-loop sensitivity on six published simulation layouts."""

import argparse
import csv
import hashlib
import io
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
UAV = HERE.parents[1]
sys.path[:0] = [str(HERE), str(UAV / "src"), str(UAV / "isaac_lab")]
try:
    import inputs as source
    from escape_protocol import DT, HORIZON, exit_plane, exited
    from inputs import frozen

    from uav_nav.kinematics import Config, KinematicEnv, segment_distance
finally:
    del sys.path[:3]

CONDITIONS = ("ideal", "previous_scan", "yaw_plus_10_deg", "known_offset_corrected")
CFG = Config(dt=DT, max_steps=HORIZON)
OUTCOMES = ("success", "collision", "timeout")


class Planar(KinematicEnv):
    """Use the project's CPU motion and swept contact model with 720-ray sensing."""

    def __init__(self, layout):
        super().__init__(CFG)
        self.layout = layout

    def observe(self):
        return frozen.observation(self.layout, self.position, self.velocity)


def observed(condition, obs, previous):
    """Isolate range faults. Goal and velocity stay current and in ENU."""
    source.validate_obs(obs)
    if condition == "ideal":
        return obs
    if condition == "previous_scan":
        # Initialise from the first observation at rest. Never carry across layouts.
        if previous is None:
            return obs
        source.validate_obs(previous)
        return previous[:36] + obs[36:]
    if condition in ("yaw_plus_10_deg", "known_offset_corrected"):
        # Bias only the range indices, then undo the known synthetic permutation.
        scan = [obs[35]] + obs[:35]
        if condition == "known_offset_corrected":
            scan = scan[1:] + scan[:1]
        return scan + obs[36:]
    raise ValueError("Unknown condition")


def clearance(layout, a, b):
    """Minimum simulated signed perimeter clearance along one straight segment."""
    nearest = CFG.half_world - max(map(abs, (*a, *b)))
    for x, y, r in layout["obstacles"]:
        nearest = min(nearest, segment_distance(a, b, (x, y)) - r)
    return nearest - CFG.vehicle_radius


def rollout(action, layout, method, condition):
    env = Planar(layout)
    obs, _ = env.reset(seed=layout["layout_seed"], options=layout)
    plane = exit_plane(layout)
    positions, guards = [env.position], []
    previous = None
    closest = clearance(layout, env.position, env.position)
    for step in range(1, HORIZON + 1):
        sensed = observed(condition, obs, previous)
        previous = obs
        if min(sensed[:36]) * CFG.sensor_range <= 0.55:
            guards.append(step)
        raw = action(method, sensed)
        v = frozen.limit(raw, env.velocity, sensed, DT)
        obs, _, done, truncated, info = env.step(v)
        closest = min(closest, clearance(layout, positions[-1], env.position))
        positions.append(env.position)
        if done or truncated:
            break
    flags = [key for key in OUTCOMES if info[key]]
    source.require(len(flags) == 1 and step == info["steps"], "Incomplete episode")
    crossing = (
        next((k for k, xy in enumerate(positions) if exited(plane, xy)), None)
        if plane
        else None
    )
    return {
        "track": "synthetic_cpu",
        "layout": layout["id"],
        "layout_seed": layout["layout_seed"],
        "method": method,
        "policy_seed": 27 if method == "PPO" else None,
        "condition": condition,
        "outcome": flags[0],
        "steps": step,
        "elapsed_s": round(step * DT, 1),
        "exit_s": round(crossing * DT, 1) if crossing is not None else None,
        "path_m": round(info["path_length_m"], 9),
        "goal_distance_m": round(info["goal_distance_m"], 9),
        "min_clearance_m": round(closest, 9),
        "guard_steps": len(guards),
        "guard_indices": guards,
        "path": [[round(x, 9), round(y, 9)] for x, y in positions],
    }


def summarize(episodes, method, condition):
    group = [
        r for r in episodes if r["method"] == method and r["condition"] == condition
    ]
    source.require(
        tuple(r["layout"] for r in group) == source.LAYOUTS, "Unpaired layouts"
    )
    traps = [r for r in group if r["layout"].startswith("u_trap-")]
    counts = {k: sum(r["outcome"] == k for r in group) for k in OUTCOMES}
    return dict(
        method=method,
        condition=condition,
        n=len(group),
        **counts,
        u_n=len(traps),
        u_exit=sum(r["exit_s"] is not None for r in traps),
        u_success=sum(r["outcome"] == "success" for r in traps),
        guard_episodes=sum(r["guard_steps"] > 0 for r in group),
        guard_steps=sum(r["guard_steps"] for r in group),
        total_steps=sum(r["steps"] for r in group),
    )


def render():
    source.require(
        (
            CFG.dt,
            CFG.max_steps,
            CFG.vehicle_radius,
            CFG.goal_radius,
            CFG.half_world,
            CFG.speed,
            CFG.sensor_range,
        )
        == (0.1, 240, 0.2, 0.35, 6.0, 1.0, 6.0),
        "Kinematic protocol changed",
    )
    action = source.load_policy()
    bank = frozen.load_layouts()
    source.require(set(bank) == set(source.LAYOUTS), "Scored layouts changed")
    episodes = []
    for key in source.LAYOUTS:
        for method in source.METHODS:
            cases = [rollout(action, bank[key], method, c) for c in CONDITIONS]
            source.require(
                cases[-1] == cases[0] | {"condition": CONDITIONS[-1]},
                "Inverse permutation changed a recorded trajectory",
            )
            episodes.extend(cases)
    summary = [summarize(episodes, m, c) for c in CONDITIONS for m in source.METHODS]
    files = (
        "src/uav_nav/kinematics.py",
        "isaac_lab/escape_protocol.py",
        "research/CrossSim/Policy/layouts.json",
        "research/CrossSim/Policy/frozen.py",
        "research/FlightStudy/Sim/controller.py",
        "research/ScanStudy/inputs.py",
        "research/ScanStudy/planar.py",
    )
    report = {
        "track": "Supplementary synthetic CPU closed loop",
        "actor_source": "study01",
        "seed": 27,
        "actor_sha256": source.digest(source.FIXTURES / "actor_v2.json"),
        "input_sha256": {
            name: (source.source_digest if name.endswith(".py") else source.digest)(
                UAV / name
            )
            for name in files
        },
        "hash_convention": "Python sources use LF line endings. Data and actor files use their original bytes.",
        "model": "src/uav_nav/kinematics.py KinematicEnv.step. Fixed-height horizontal ENU, zero initial speed, integrated limited velocity and exact state feedback. No vehicle dynamics or communication delay.",
        "sensing": "research/CrossSim/Policy/frozen.py observation and limit. 720 analytic rays reduced to 36 sector minima. Stop guard at range <= 0.55 m, speed cap 1 m/s. The policy and guard see the same scan.",
        "scoring": "Swept disc radius 0.2 m against cylinders or center reaches a wall limit of +/-5.8 m. Collision precedes goal within 0.35 m, then timeout at step 240. U exit uses isaac_lab/escape_protocol.py exit_plane, 0.5 m past both tips.",
        "clock": "0.1 s per step. Path is [east_m, north_m] from step 0. Guard indices are 1-based. Elapsed includes failures. Only compare time to goal and route length on common successes.",
        "conditions": {
            "ideal": "Current analytical scan.",
            "previous_scan": "First observation current at rest, then 100 ms old ranges. Current goal and velocity.",
            "yaw_plus_10_deg": "Move each range one sector counterclockwise. Goal and velocity unchanged.",
            "known_offset_corrected": "Invert the known synthetic one-bin shift. An identity check, not a calibration estimate.",
        },
        "limitations": "Six familiar layouts per condition. Same layouts reused, deterministic, no independent replications. Synthetic paths only. No Gazebo, Isaac Lab, ROS 2 or hardware validation.",
        "summary": summary,
        "episodes": episodes,
    }
    table = io.StringIO()
    fields = [k for k in episodes[0] if k not in ("guard_indices", "path")]
    writer = csv.DictWriter(
        table, fieldnames=fields, extrasaction="ignore", lineterminator="\n"
    )
    writer.writeheader()
    writer.writerows(episodes)
    return {
        "json": (
            json.dumps(report, allow_nan=False, separators=(",", ":")) + "\n"
        ).encode(),
        "csv": table.getvalue().encode(),
    }


def viewer(report_bytes):
    report = json.loads(report_bytes)
    payload = {
        "layouts": frozen.load_layouts(),
        "episodes": report["episodes"],
        "summary": report["summary"],
        "actor": report["actor_sha256"],
        "sha256": hashlib.sha256(report_bytes).hexdigest(),
    }
    template = (HERE / "paths.html.in").read_text(encoding="utf-8")
    embedded = json.dumps(payload, separators=(",", ":"), allow_nan=False).replace(
        "<", r"\u003c"
    )
    return template.replace("@@RECORDS@@", embedded).encode("utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out",
        type=Path,
        default=UAV / "runs/scan-study",
        help="Fresh output directory",
    )
    parser.add_argument(
        "--check", action="store_true", help="Verify an existing run without writing"
    )
    args = parser.parse_args()
    data = render()
    files = {
        "planar.csv": data["csv"],
        "planar.json": data["json"],
        "Paths.html": viewer(data["json"]),
    }
    if args.check:
        for name, expected in files.items():
            source.require(
                (args.out / name).read_bytes() == expected,
                f"Stored output differs: {name}",
            )
    else:
        args.out.mkdir(parents=True, exist_ok=False)
        created = []
        try:
            for name, value in files.items():
                path = args.out / name
                with path.open("xb") as stream:
                    created.append(path)
                    stream.write(value)
        except BaseException:
            for path in created:
                path.unlink(missing_ok=True)
            if not any(args.out.iterdir()):
                args.out.rmdir()
            raise
    print("Synthetic CPU only. Success / collision / timeout per six layouts")
    for row in json.loads(data["json"])["summary"]:
        print(
            row["method"],
            row["condition"],
            *(row[name] for name in OUTCOMES),
            "guard steps",
            row["guard_steps"],
        )
    print("Verified" if args.check else "Wrote", args.out / "Paths.html")


if __name__ == "__main__":
    main()
