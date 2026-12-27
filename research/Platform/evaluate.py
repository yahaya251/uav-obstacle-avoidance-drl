"""Evaluate exported policies on the same 106 Qingyun-2 Isaac Lab layouts."""

import argparse
from datetime import datetime, timezone
import gzip
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
LAB = ROOT / "isaac_lab"
STUDY = HERE.parent / "FlightStudy"
sys.path[:0] = [str(HERE), str(LAB), str(ROOT / "src")]

from escape_actor import CROSS, LAYOUT_SHA256, checked_json, selected_actor
from escape_protocol import DT, HORIZON, counts, layouts, sha, stress_layout
import platform_model as pm

METHODS = ("APF", "PPO-frozen", "PPO")


def banks():
    from uav_nav.benchmark.experiment import FAMILIES, make_layout

    groups = dict(paired=list(checked_json(CROSS / "layouts.json", LAYOUT_SHA256).values()),
                  standard=[make_layout(90000+i, FAMILIES[i % 5]) for i in range(60)],
                  varied=[stress_layout(91000+i) for i in range(40)])
    shapes, seeds = set(), set()
    for bank in [layouts(split) for split in ("train", "augmented", "validation", "variation")] + list(groups.values()):
        for row in bank:
            signature = json.dumps([row[key] for key in ("start", "goal", "obstacles")])
            if signature in shapes or row["layout_seed"] in seeds:
                raise ValueError("Repeated layout geometry or seed")
            shapes.add(signature)
            seeds.add(row["layout_seed"])
    return groups


def actors(study):
    selection, chosen = selected_actor(study)
    if selection.get("platform_sha256") != pm.SPEC_HASH:
        raise ValueError("This PPO was not selected for the current Qingyun-2 profile")
    if selection.get("input_width") != pm.OBS_WIDTH:
        raise ValueError("Expected the retrained coverage-aware policy")
    _, frozen = selected_actor(HERE / "Prior")
    if sha(frozen) == sha(chosen):
        raise ValueError("Expected two distinct actors")
    return dict(zip(METHODS, (None, frozen, chosen), strict=True))


def sources():
    paths = [HERE / key for key in ("evaluate.py", "platform_model.py", "mid360_torch.py", "qingyun2.json")]
    paths += [LAB / name for name in ("escape_policy.py", "escape_eval.py", "escape_train.py",
                                     "escape_protocol.py", "escape_actor.py", "uav_isaac/geometry.py",
                                     "uav_isaac/env_cfg.py", "uav_isaac/env.py", "uav_isaac/__init__.py")]
    return {p.relative_to(ROOT).as_posix(): sha(p) for p in paths}


def inspect_stage(env, bank):
    """Read the authored prim values and compare all start exposures to NumPy."""
    import numpy as np
    from pxr import UsdPhysics

    geo = env.geometry
    reference, valid = [], []
    altitude = pm.NAV["height_agl_m"] + pm.HEIGHT / 2
    for i, layout in enumerate(bank):
        root = f"/World/envs/env_{i}/UAV"
        get = env.scene.stage.GetPrimAtPath
        mass = UsdPhysics.MassAPI(get(root)).GetMassAttr().Get()
        if abs(mass - pm.AIR["sim_mass_kg"]) > 1e-5:
            raise ValueError("Incorrect vehicle mass in USD")
        if not UsdPhysics.RigidBodyAPI(get(root)).GetKinematicEnabledAttr().Get():
            raise ValueError("Unexpected dynamics model")
        for j, (x, y) in enumerate(pm.HUBS):
            hub = get(root+f"/Rotor_{j}").GetAttribute("xformOp:translate").Get()
            if not np.allclose(hub, (x, y, pm.PROXY["rotor_z_m"]), atol=1e-6):
                raise ValueError("Incorrect rotor position")
        sensor = get(root + "/MID360")
        angles = [sensor.GetAttribute("xformOp:rotate" + a).Get() for a in "XYZ"]
        if not (np.allclose(angles, pm.LASER["driver_rpy_deg"])
                and np.allclose(sensor.GetAttribute("xformOp:translate").Get(), pm.LASER["sim_origin_body_m"])):
            raise ValueError("Incorrect sensor pose in USD")
        ranges, counts, _ = pm.project(*pm.raycast(layout, [*layout["start"], altitude]))
        reference.append(ranges)
        valid.append(counts > 0)
    observed, flags = geo.ranges(geo.start, with_support=True)
    if not np.array_equal(np.asarray(valid), flags.cpu().numpy()):
        raise ValueError("Inconsistent sector support at reset")
    observed = observed.cpu().numpy()
    error = np.abs(observed - np.asarray(reference))
    if np.max(error) > 1e-3:
        raise ValueError(f"Invalid start sectors {np.unravel_index(error.argmax(), error.shape)} {error.max()}")
    return dict(prims_checked=len(bank), sectors=int(error.size), max_sector_error_m=float(error.max()),
                mass_kg=float(mass), kinematic=True, flags_checked=int(flags.numel()),
                input_width=pm.OBS_WIDTH, missing_flags=int((~flags).sum()))


def run(study, out):
    import uav_isaac

    uav_isaac.use_qingyun()
    from isaaclab.app import launch_simulation  # noqa: F401
    import torch
    from escape_eval import rollout
    from escape_policy import EscapePolicy
    from escape_train import simulator

    torch.set_num_threads(1)
    policies = actors(study)
    groups = banks()
    bank = [row for group in groups.values() for row in group]
    which = {row["id"]: key for key, group in groups.items() for row in group}
    out.mkdir(parents=True, exist_ok=False)
    (out / "layouts.json").write_text(json.dumps(groups, indent=1), encoding="ascii")
    info = dict(start=datetime.now(timezone.utc).isoformat(), mode="Isaac Lab fixed-height kinematics",
                device=torch.cuda.get_device_name(0), code=sources(), dt=DT, horizon=HORIZON,
                actors={key: sha(p) for key, p in policies.items() if p}, split_counts={})
    runs = []
    with simulator(bank, 7, "cuda:0") as env:
        info["stage"] = inspect_stage(env, bank)
        print("USD and start observations", info["stage"], flush=True)
        step = env._pre_physics_step

        def capture(actions):
            step(actions)
            env.trace_pose = env.position.clone()

        env._pre_physics_step = capture
        for method, actor in policies.items():
            if actor is None:
                act = env.geometry.apf_action
            else:
                policy = EscapePolicy(actor, "cuda:0")
                policy.reset(len(bank))
                act = policy.act
            current = rollout(env, bank, act, method)
            for row in current:
                row["split"] = which[row["layout_id"]]
                if len(row["path"]) != row["steps"] + 1:
                    raise RuntimeError("Wrong trajectory")
            info["split_counts"][method] = {key: counts([r for r in current if r["split"] == key]) for key in groups}
            print(method, info["split_counts"][method], flush=True)
            runs.extend(current)
        with gzip.open(out / "episodes.json.gz", "wt", encoding="ascii") as file:
            json.dump(runs, file, allow_nan=False, separators=(",", ":"))
        info.update(status="completed", end=datetime.now(timezone.utc).isoformat(),
                    files={name: sha(out / name) for name in ("episodes.json.gz", "layouts.json")})
        (out / "manifest.json").write_text(json.dumps(info, indent=2, allow_nan=False), encoding="ascii")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=HERE / "Fixtures")
    parser.add_argument("--output", type=Path, required=True)
    options = parser.parse_args()
    run(options.study.resolve(), options.output.resolve())
