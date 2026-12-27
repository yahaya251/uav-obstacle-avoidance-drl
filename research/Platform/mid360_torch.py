"""Fixed-height Mid-360 projection for the Qingyun-2 Isaac Lab profile.

Use the even exposure at each 100 ms policy tick. The intermediate 50 ms
exposure is not used, just as the guest consumes the latest frame only.
"""

import math
import torch

from platform_model import HEIGHT, LASER, LIO, MAX_RANGE, NAV, directions


def mount(geo):
    if list(LASER["sim_origin_body_m"][:2]) != [0, 0]:
        raise ValueError("The fixed-height kernel requires a centred horizontal origin")
    # Use double precision for indexing independently of the policy dtype.
    r = directions(0)
    import numpy as np
    horizontal = np.linalg.norm(r[:, :2], axis=1)
    north_east = r[:, :2] / horizontal[:, None]
    slope = r[:, 2] / horizontal
    z0 = LASER["sim_origin_body_m"][2]
    caps = NAV["max_delta_z_m"]
    altitude = NAV["height_agl_m"] + HEIGHT/2
    # Only discard beams which cannot intersect the observation band even
    # at the closest collision-free centre distance. Retain every ray here.
    geo.unit = geo.start.new_tensor(north_east)
    geo.slope = geo.start.new_tensor(slope)
    geo.horiz = geo.start.new_tensor(horizontal)
    geo.z0 = z0
    geo.low = -min(caps, altitude)
    geo.wall_high = min(caps, NAV["wall_top_m"]-altitude)
    geo.post_high = min(caps, NAV["post_height_m"]-altitude)
    if not geo.low < z0 < geo.post_high <= geo.wall_high:
        raise ValueError("Sensor must be inside the navigation height band")
    bins = np.floor(np.arctan2(r[:, 1], r[:, 0]) * (18 / np.pi) + .5).astype(int) % 36
    geo.bins = torch.as_tensor(bins, device=geo.start.device, dtype=torch.long)
    geo.wall_inv = torch.where(geo.unit.abs()>1e-12, geo.unit.reciprocal(), torch.inf)
    geo.wall_xy = geo.half_world * geo.unit.sign()
    geo.has_posts = tuple(i for i in range(geo.circles.shape[1]) if bool(geo.obstacle_mask[:, i].any()))


def scan(geo, position):
    """Each ray uses its first physical intersection before height filtering."""
    wall = ((geo.wall_xy - position[:, None, :]) * geo.wall_inv).amin(dim=-1)
    # For cylinders only the first side hit is applicable at this origin
    # height. Above-post rays cannot re-enter a post before meeting the wall.
    nearest = wall.clamp_min(0.)
    for j in geo.has_posts:
        delta = geo.circles[:, j, :2] - position
        dot = delta[:, :1] * geo.unit[:, 0] + delta[:, 1:] * geo.unit[:, 1]
        c = delta.square().sum(1, keepdim=True) - geo.radius_sq[:, j:j+1]
        disc = dot.square() - c
        hit = dot - disc.clamp_min(0.).sqrt()
        z = geo.z0 + hit * geo.slope
        valid = ((disc >= 0.) & (hit >= 0.) & (hit < nearest) & geo.obstacle_mask[:, j:j+1]
                 & (z <= NAV["post_height_m"] - NAV["height_agl_m"] - HEIGHT/2))
        nearest = torch.where(valid, hit, nearest)
    z = geo.z0 + nearest * geo.slope
    slant = nearest / geo.horiz
    visible = ((z >= geo.low) & (z <= geo.wall_high)
               & (slant >= LASER["physical_min_m"]) & (slant <= MAX_RANGE))
    reduced = torch.where(slant < LIO["blind_m"], 0., nearest)
    # Infinity retains the absence of a return until after sector reduction.
    # A finite, far hit and a missing sector both clip to 6 m but differ in support.
    distances = reduced.masked_fill(~visible, torch.inf)
    result = position.new_full((position.shape[0], NAV["sector_count"]), torch.inf)
    result.scatter_reduce_(1, geo.bins.expand(position.shape[0], -1), distances, reduce="amin")
    return result.clamp_max(NAV["policy_range_m"]), result.isfinite()


def author(stage, root, box, cylinder):
    """Draw the envelope, rotor centres, skids and optical head in metres."""
    from platform_model import AIR, HUBS, PROXY, WIDTH, LENGTH
    from pxr import UsdGeom

    dark, teal = (0.07, 0.12, 0.16), (0.02, 0.55, 0.52)
    body = root + "/UAV"
    for idx, angle in enumerate((45., -45.)):
        box(stage, f"{body}/Arm_{idx}", (AIR["wheelbase_m"], .022, .022), (0, 0, 0),
            teal, yaw_degrees=angle)
    for idx, (x, y) in enumerate(HUBS):
        cylinder(stage, f"{body}/Rotor_{idx}", PROXY["rotor_radius_m"], .01,
                 (x, y, PROXY["rotor_z_m"]), dark)
        box(stage, f"{body}/Leg_{idx}", (.014, .014, .13),
            (math.copysign(.064, x), math.copysign(.109, y), -.078), dark)
    for i, sign in enumerate((-1., 1.)):
        box(stage, f"{body}/GuardX_{i}", (LENGTH,.009,.04), (0,sign*(WIDTH/2-.0045),.04), teal)
        box(stage, f"{body}/GuardY_{i}", (.009,WIDTH,.04), (sign*(LENGTH/2-.0045),0,.04), teal)
        box(stage, f"{body}/Skid_{i}", (.29,.016,.018), (0,sign*.109,-HEIGHT/2+.009), dark)
    box(stage, body+"/Bracket", (.092,.086,.04), (0,0,.066), dark)
    cylinder(stage, body+"/MID360", LASER["housing_m"][0]/2, LASER["housing_m"][2],
             LASER["sim_origin_body_m"], (1., .63, .06))
    mount_xf = UsdGeom.Xformable(stage.GetPrimAtPath(body+"/MID360"))
    mount_xf.AddRotateZOp().Set(float(LASER["driver_rpy_deg"][2]))
    mount_xf.AddRotateYOp().Set(float(LASER["driver_rpy_deg"][1]))
    mount_xf.AddRotateXOp().Set(float(LASER["driver_rpy_deg"][0]))
