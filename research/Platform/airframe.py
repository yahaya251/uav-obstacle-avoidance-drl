"""Assemble the Qingyun-2 proxy using only local PX4 SITL plugin and IMU definitions."""

import copy
import math
import xml.etree.ElementTree as ET

from platform_model import (
    AIR, HEIGHT, HUBS, LASER, LENGTH, MAX_RANGE, NAV, PROXY, WIDTH, command_params,
)

MODEL = "wia_qingyun2"


def values(x):
    return " ".join(f"{v:.15g}" for v in x)


def add(root, key, value):
    node = ET.SubElement(root, key)
    node.text = str(value)
    return node


def pose(node, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    return add(node, "pose", values((*xyz, *rpy)))


def shape(link, name, size, xyz, color=None, yaw=0):
    part = ET.SubElement(link, "visual" if color else "collision", name=name)
    pose(part, xyz, (0, 0, yaw))
    geom = ET.SubElement(part, "geometry")
    if len(size) == 3:
        add(ET.SubElement(geom, "box"), "size", values(size))
    else:
        cyl = ET.SubElement(geom, "cylinder")
        add(cyl, "radius", size[0])
        add(cyl, "length", size[1])
    if color:
        mat = ET.SubElement(part, "material")
        add(mat, "diffuse", color)
        add(mat, "ambient", color)
    return part


def vehicle(assets, layout):
    """Build a fresh SDF model inside the world. Leave vendor assets unchanged."""
    root = ET.parse(assets / "models/x500_base/model.sdf").find("model")
    root.set("name", MODEL)
    root.find("pose").text = values((*layout["start"], HEIGHT/2 + 0.004, 0, 0, 0))
    for link in root.findall("link"):
        for element in list(link):
            if element.tag in ("visual", "collision"):
                link.remove(element)
    base = root.find("link[@name='base_link']")
    # The local PX4 template's non-SDF gz_frame_id is redundant for this
    # bridge, which binds the IMU, magnetometer and pressure sensor by topic.
    for sensor in base.findall("sensor"):
        for tag in sensor.findall("gz_frame_id"):
            sensor.remove(tag)
    rotor_mass = PROXY["rotor_mass_kg"]
    body_mass = AIR["sim_mass_kg"] - 4 * rotor_mass
    base.find("inertial/mass").text = str(body_mass)
    for key, side1, side2 in (("ixx", WIDTH, HEIGHT), ("iyy", LENGTH, HEIGHT), ("izz", LENGTH, WIDTH)):
        base.find("inertial/inertia/" + key).text = str(body_mass * (side1**2 + side2**2) / 12)
    # One enclosing box prevents unmodelled guard gaps. A rigid proxy, not CAD.
    shape(base, "protected_envelope", AIR["envelope_m"], (0, 0, 0))
    teal, dark, gold = "0.06 0.55 0.55 1", "0.09 0.13 0.19 1", "0.99 0.62 0.16 1"
    shape(base, "body", (0.226, 0.146, 0.134), (0, 0, -0.008), teal)
    shape(base, "forward", (0.03, 0.119, 0.07), (0.114, 0, 0), gold)
    for sign in (-1, 1):
        side = str(sign + 1)
        shape(base, "arm"+side, (AIR["wheelbase_m"], 0.022, 0.022),
              (0, 0, 0), dark, sign * math.pi/4)
        shape(base, "rail_x"+side, (LENGTH, 0.009, 0.04), (0, sign*(WIDTH/2-0.0045), 0.04), dark)
        shape(base, "rail_y"+side, (0.009, WIDTH, 0.04), (sign*(LENGTH/2-0.0045), 0, 0.04), dark)
        shape(base, "skid"+side, (0.29, 0.016, 0.018), (0, sign*0.109, -HEIGHT/2+0.009), dark)
        for direction in (-1, 1):
            shape(base, f"leg{side}_{direction+1}", (0.014, 0.014, 0.13),
                  (0.064*direction, sign*0.109, -0.078), dark)
    sensor_pose = LASER["sim_origin_body_m"]
    shape(base, "lidar_platform", (0.092, 0.086, 0.04), (0, 0, 0.066), dark)
    rpy = list(map(math.radians, LASER["driver_rpy_deg"]))
    sensor = shape(base, "mid360", (LASER["housing_m"][0]/2, LASER["housing_m"][2]), sensor_pose, gold)
    sensor.find("pose").text = values((*sensor_pose, *rpy))
    for i, (x, y) in enumerate(HUBS):
        link = root.find(f"link[@name='rotor_{i}']")
        link.find("pose").text = values((x, y, PROXY["rotor_z_m"], 0, 0, 0))
        link.find("inertial/mass").text = str(rotor_mass)
        r = PROXY["rotor_radius_m"]
        for key, fraction in (("ixx", .25), ("iyy", .25), ("izz", .5)):
            link.find("inertial/inertia/"+key).text = str(rotor_mass * r**2 * fraction)
        shape(link, "swept_disk", (r, 0.006), (0, 0, 0), "0.16 0.30 0.38 0.55")
        shape(link, "blade", (2*r, 0.017, .008), (0, 0, 0), teal)
    motors = ET.parse(assets / "models/x500/model.sdf").findall(
        "model/plugin[@name='gz::sim::systems::MulticopterMotorModel']")
    if len(motors) != 4:
        raise RuntimeError("Unexpected PX4 motor template")
    for motor in motors:
        motor = copy.deepcopy(motor)
        number = motor.find("motorNumber")
        if number is not None:
            number.tag = "actuator_number"
        if motor.find("robotNamespace") is None:
            add(motor, "robotNamespace", MODEL)
        root.append(motor)
    plugin = ET.SubElement(root, "plugin", filename="libWiaMid360.so", name="wia::Mid360")
    config = dict(origin=values(sensor_pose), mount_rpy=values(rpy), room_half=NAV["room_half_m"],
                  vertical_min=math.radians(LASER["vertical_deg"][0]),
                  vertical_max=math.radians(LASER["vertical_deg"][1]),
                  min_range=LASER["physical_min_m"], max_range=MAX_RANGE, rate=LASER["driver_hz"],
                  columns=LASER["azimuth_samples"], rows=LASER["elevation_samples"],
                  post_height=NAV["post_height_m"], wall_top=NAV["wall_top_m"])
    for k, v in config.items():
        add(plugin, k, v)
    for post in layout["obstacles"]:
        add(plugin, "post", values(post))
    return root


def apply_sitl(env):
    # Keep the PX4 simulation backend and its managed guest identity checks.
    for key, value in command_params().items():
        env["PX4_PARAM_" + key] = str(value)
