"""Audit saved simulator settings and rebuild every recorded point-cloud observation."""

import hashlib
import math
from bisect import bisect_left

import numpy as np

import platform_model as pm
from airframe import MODEL


def require(value, message):
    if not value:
        raise ValueError(message)


def vector(text, expected):
    actual = list(map(float, text.split()))
    return len(actual) == len(expected) and np.allclose(actual, expected, atol=1e-9, rtol=0)


def inputs(study, cross):
    paths = [pm.ROOT / name for name in (
        "airframe.py", "qingyun2.json", "sensor_link.py", "platform_model.py", "mid360.cc",
        "mid360_receiver.hh", "build_platform.py",
    )]
    paths.extend(study / "Sim" / name for name in (
        "approach.py", "harness.py", "feedback.py", "observe.cc", "start.sh",
        "local.xml", "pace.cc", "read_power.py",
    ))
    return paths + [cross / "Guest" / name for name in ("arena.py", "contact_check.py")]


def check_world(world, layout):
    from platform_model import AIR, HEIGHT, HUBS, LASER, MAX_RANGE, NAV, PROXY

    model = world.find(f"model[@name='{MODEL}']")
    require(model is not None and world.find("include") is None, "Unexpected vehicle model")
    require(vector(model.findtext("pose"), [*layout["start"], HEIGHT/2 + .004, 0, 0, 0]), "Spawn")
    links = model.findall("link")
    mass = sum(float(node.findtext("inertial/mass")) for node in links)
    require(len(links) == 5 and abs(mass - AIR["sim_mass_kg"]) < 1e-9, "Total simulated mass")
    body = model.find("link[@name='base_link']")
    collision = body.find("collision[@name='protected_envelope']")
    require(vector(collision.findtext("geometry/box/size"), AIR["envelope_m"])
            and len(model.findall("link/collision")) == 1, "Wrong protective envelope")
    dim = AIR["envelope_m"]
    for i, key in enumerate(("ixx", "iyy", "izz")):
        other = sum(v * v for j, v in enumerate(dim) if i != j)
        expected = (mass - 4 * PROXY["rotor_mass_kg"]) * other / 12
        require(math.isclose(float(body.findtext("inertial/inertia/"+key)), expected), key)
    motors = model.findall("plugin[@name='gz::sim::systems::MulticopterMotorModel']")
    require(len(motors) == 4, "Motor count")
    for i, (x, y) in enumerate(HUBS):
        link = model.find(f"link[@name='rotor_{i}']")
        require(vector(link.findtext("pose"), [x, y, PROXY["rotor_z_m"], 0, 0, 0])
                and math.isclose(float(link.findtext("inertial/mass")), PROXY["rotor_mass_kg"]),
                "Rotor placement or mass")
        require(motors[i].findtext("jointName") == f"rotor_{i}_joint", "Motor order")
    sensor = model.find("plugin[@name='wia::Mid360']")
    require(sensor is not None and sensor.get("filename") == "libWiaMid360.so", "Sensor plugin")
    rpy = np.deg2rad(LASER["driver_rpy_deg"])
    require(vector(sensor.findtext("mount_rpy"), rpy)
            and vector(sensor.findtext("origin"), LASER["sim_origin_body_m"])
            and vector(body.findtext("visual[@name='mid360']/pose"), [*LASER["sim_origin_body_m"], *rpy]),
            "Sensor mounting")
    expected = dict(room_half=NAV["room_half_m"], vertical_min=math.radians(LASER["vertical_deg"][0]),
                    vertical_max=math.radians(LASER["vertical_deg"][1]), min_range=LASER["physical_min_m"],
                    max_range=MAX_RANGE, rate=LASER["driver_hz"], columns=LASER["azimuth_samples"],
                    rows=LASER["elevation_samples"], post_height=NAV["post_height_m"], wall_top=NAV["wall_top_m"])
    for name, value in expected.items():
        require(math.isclose(float(sensor.findtext(name)), value), "Sensor setting " + name)
    for post, shape in zip(sensor.findall("post"), layout["obstacles"], strict=True):
        require(vector(post.text, shape), "Sensor and actor see different obstacles")
    for node in world.findall("model[@name='arenas']/link/collision"):
        if node.get("name").startswith("post"):
            require(float(node.findtext("geometry/cylinder/length")) == NAV["post_height_m"]
                    and float(node.findtext("pose").split()[2]) == NAV["post_height_m"]/2, "Post height")


def check_stack(capture, cfg, power):
    from pyulog import ULog

    require(cfg["platform"] == pm.SPEC_HASH and cfg["lidar_binary_sha256"], "Unmatched profile")
    log = (capture / "gazebo.log").read_text(errors="replace")
    require(f"WIA Mid-360 system active {pm.LASER['driver_hz']} Hz {pm.POINTS} rays per frame" in log
            and "WIA paced physics active" in log, "Missing Gazebo systems")
    reviewed = pm.command_params()
    require(cfg["px4_params"] == reviewed, "PX4 override mismatch")
    actual = ULog(str(capture / power["ulog"]), message_name_filter_list=["battery_status"]).initial_parameters
    for name, value in reviewed.items():
        require(name in actual and math.isclose(value, actual[name], abs_tol=1e-6, rel_tol=0),
                "Incorrect ULog setting " + name)


def replay(capture, layout, decisions, poses):
    """Compare independently calculated exposures with the simulator and saved inputs."""
    ticks = [p["sim_s"] for p in poses]
    previous = -1
    out = dict(cloud_samples=0, max_cloud_age_s=0., max_origin_gap_m=0., max_sensor_error_m=0.,
               points_returned=0, points_in_band=0, missing_sectors=0, blind_hits=0,
               input_width=pm.OBS_WIDTH, capped_returns=0, flags_checked=0)
    for i, rec in enumerate(decisions):
        frame = rec["lidar"]
        t = frame["stamp"]
        age = rec["t"] - t
        require(-1e-7 <= age <= .15 and t > previous, "Stale or duplicated cloud")
        previous = t
        tick = round(t * pm.LASER["driver_hz"])
        require(-1e-7 <= t - tick / pm.LASER["driver_hz"] <= .004001
                and frame["phase"] == tick % 2, "Exposure time")
        j = bisect_left(ticks, t)
        sample = min(poses[max(0, j-1):j+1], key=lambda p: abs(p["sim_s"]-t))
        gap = math.dist(frame["origin"], [sample["x"], sample["y"], sample["z"]])
        require(abs(sample["sim_s"] - t) < .025 and gap < .03, "Exposure and vehicle disagree")
        cloud, offset = pm.raycast(layout, frame["origin"], np.rad2deg(frame["rpy_rad"]), frame["phase"])
        ranges, counts, near = pm.project(cloud, offset)
        require(len(cloud) == frame["points"] and int(counts.sum()) == frame["band"] > 0
                and np.max(np.abs(offset-frame["offset"])) < 1e-8 and frame["near"] == near
                and np.flatnonzero(counts == 0).tolist() == frame["missing"], "Sensor return mismatch")
        pm.validate_observation(rec["obs"])
        require(np.array_equal(rec["obs"][40:], counts > 0), "Incorrect sector coverage supplied to policy")
        out["flags_checked"] += len(counts)
        out["capped_returns"] += int(np.count_nonzero((counts > 0) & (ranges == pm.NAV["policy_range_m"])))
        error = float(np.max(np.abs(ranges - pm.NAV["policy_range_m"] * np.array(rec["obs"][:36]))))
        require(error <= 1e-5, f"Sector mismatch at decision {i+1}")
        if i % 40 == 0:
            saved = np.load(capture / f"cloud-{i:03d}.npy", allow_pickle=False)
            require(hashlib.sha256(saved).hexdigest() == frame["sha256"] and saved.shape == cloud.shape
                    and np.allclose(saved, cloud, rtol=0, atol=2e-6), "Archived XYZ mismatch")
            out["cloud_samples"] += 1
        out["max_cloud_age_s"] = max(age, out["max_cloud_age_s"])
        out["max_origin_gap_m"] = max(gap, out["max_origin_gap_m"])
        out["max_sensor_error_m"] = max(error, out["max_sensor_error_m"])
        out["points_returned"] += len(cloud)
        out["points_in_band"] += frame["band"]
        out["missing_sectors"] += len(frame["missing"])
        out["blind_hits"] += near
    return out
