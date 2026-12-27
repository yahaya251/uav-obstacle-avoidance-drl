"""Kit-only presentation primitives for the paired fixed-altitude demonstration."""
from math import cos, sin, tau

import omni.ui as ui
from omni.kit.viewport.utility import get_active_viewport_window
from pxr import Gf, UsdGeom

from paired_core import PAIRS, SIDES
from uav_isaac.env import _box, _cylinder


# USD colours are RGB. Kit label colours use packed ABGR.
COLOURS = {"APF": (0.88, 0.33, 1.0), "PPO": (0.02, 0.88, 1.0)}
INK = {"APF": 0xFFFFA4F1, "PPO": 0xFFFFE141}
PANEL = 0xF024180F


def stroke(stage, path, colour, width, points):
    line = UsdGeom.BasisCurves.Define(stage, path)
    line.CreateTypeAttr(UsdGeom.Tokens.linear)
    line.CreateWrapAttr(UsdGeom.Tokens.nonperiodic)
    line.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
    line.CreateWidthsAttr([width])
    line.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    line.CreateCurveVertexCountsAttr([len(points)])
    line.CreatePointsAttr(points)
    return line


def flight_visual(stage, root, side, height):
    """One visual projection of the scored state, independent of PhysX render caches."""
    import mid360_torch
    from uav_isaac import PLATFORM

    # A stopped and restarted Kit timeline can hold the last rigid-body
    # transform in Fabric even while policy steps and USD curves advance.
    # The original kinematic prim remains attached to the environment.
    # Hide only its artwork. The sibling is visual-only and has no collider.
    UsdGeom.Imageable(stage.GetPrimAtPath(root + "/UAV")).MakeInvisible()
    display = root + "/NavigationDisplay"
    position = UsdGeom.Xform.Define(stage, display).AddTranslateOp()
    body = display + "/UAV"
    UsdGeom.Xform.Define(stage, body)
    colour = COLOURS[side]
    _box(stage, body + "/Body", (.226, .146, .134), (0., 0., 0.), colour)
    mid360_torch.author(stage, display, _box, _cylinder)
    for idx in range(4):
        rotor = UsdGeom.Gprim(stage.GetPrimAtPath(f"{body}/Rotor_{idx}"))
        rotor.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
    r = PLATFORM.RADIUS
    ring = [Gf.Vec3f(r*cos(tau*i/48), r*sin(tau*i/48), .065) for i in range(49)]
    stroke(stage, display + "/Envelope", colour, .029, ring)
    # Place the trace at the same altitude as the actor to remove parallax.
    line = stroke(stage, root + "/ExecutedPath", colour, .052, [Gf.Vec3f(0, 0, height)] * 2)
    return position, line


def add_markers(stage, root, side):
    """Display-only halo and rotors. No marker has a collider or a sensor channel."""
    colour = COLOURS[side]
    marker = f"{root}/UAV/Display"
    UsdGeom.Xform.Define(stage, marker)
    _cylinder(stage, marker + "/Centre", 0.094, 0.05, (0, 0, 0.085), colour)
    for i, angle in enumerate((45.0, -45.0)):
        _box(stage, f"{marker}/Arm_{i}", (0.55, 0.05, 0.03), (0, 0, 0.06), colour, yaw_degrees=angle)
    for i, (x, y) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        p = (0.19 * x, 0.19 * y, 0.095)
        _cylinder(stage, f"{marker}/Rotor_{i}", 0.095, 0.022, p, colour)
        _cylinder(stage, f"{marker}/Hub_{i}", 0.045, 0.026, p, (0.98, 0.99, 1.0))
    ring = [Gf.Vec3f(0.45 * cos(tau*i/48), 0.45 * sin(tau*i/48), 0.09) for i in range(49)]
    stroke(stage, marker + "/Position", colour, 0.035, ring)
    return stroke(stage, root + "/ExecutedPath", colour, 0.055, [Gf.Vec3f(0, 0, 0)] * 2)


def set_trace(line, positions, altitude=0.065):
    # Keep a tiny first segment so an empty or stationary trace is always drawable.
    points = [Gf.Vec3f(x, y, altitude) for x, y in positions]
    if len(points) == 1:
        points.append(points[0] + Gf.Vec3f(0.001, 0.0, 0.0))
    line.GetCurveVertexCountsAttr().Set([len(points)])
    line.GetPointsAttr().Set(points)


class PairedHUD:
    """Fixed labels in the viewport and world-space annotations anchored to each body."""

    def __init__(self, env, policy_label, active_pairs=PAIRS):
        self.env = env
        self.origins = env.scene.env_origins.detach().cpu().tolist()
        self.roots = env.scene.env_prim_paths
        stage = env.scene.stage
        self.opacity = [UsdGeom.Imageable(stage.GetPrimAtPath(p)).CreateVisibilityAttr() for p in self.roots]
        from uav_isaac import PLATFORM
        from uav_isaac.env_cfg import ALTITUDE_M
        self.lines, self.poses = {}, {}
        self.altitude = ALTITUDE_M if PLATFORM else .065
        self.paused = False
        for slots in active_pairs:
            for i, side in zip(slots, SIDES):
                if PLATFORM:
                    self.poses[i], self.lines[i] = flight_visual(stage, self.roots[i], side, self.altitude)
                else:
                    self.lines[i] = add_markers(stage, self.roots[i], side)
        self.slots = None
        self.left_right = {"APF": "LEFT    /    APF", "PPO": "RIGHT    /    " + policy_label}
        self.status = {}
        self.viewport = get_active_viewport_window()
        if self.viewport is None:
            raise RuntimeError("No active Kit viewport available.")
        self.frame = self.viewport.get_frame("wia3002.paired.navigation")
        with self.frame:
            with ui.VStack():
                ui.Spacer(height=38)
                with ui.ZStack(height=29):
                    ui.Rectangle(style={"background_color": PANEL})
                    self.header = ui.Label("", alignment=ui.Alignment.CENTER,
                                           style={"font_size": 15, "color": 0xFFF1F7FF})
                ui.Spacer()
                with ui.HStack(spacing=2, height=62):
                    for side in SIDES:
                        with ui.ZStack(width=ui.Fraction(1)):
                            ui.Rectangle(style={"background_color": PANEL})
                            with ui.VStack():
                                ui.Rectangle(height=3, style={"background_color": INK[side]})
                                ui.Label(self.left_right[side], height=28, alignment=ui.Alignment.CENTER,
                                         style={"font_size": 19, "color": INK[side]})
                                self.status[side] = ui.Label("", height=26, alignment=ui.Alignment.CENTER,
                                                             style={"font_size": 16, "color": 0xFFFFFFFF})

    def select(self, slots, cycle):
        self.slots = slots
        for i, attr in enumerate(self.opacity):
            attr.Set(UsdGeom.Tokens.inherited if i in slots else UsdGeom.Tokens.invisible)
        left, right = (self.origins[i] for i in slots)
        east, north = (left[0] + right[0]) * 0.5, left[1]
        self.env.sim.set_camera_view(eye=(east, north - 4.6, 30.5), target=(east, north, 1.0))
        self.update(cycle)

    def playback(self, playing):
        if self.paused == (not playing):
            return
        self.paused = not playing
        self.header.text = self.caption if playing else "PAUSED     |     Press Space or select Play to resume"

    def update(self, cycle):
        phase = "NEXT PAIR SOON" if cycle.complete else "LIVE"
        family = cycle.layout["family"].replace("_", " ").upper()
        from uav_isaac import PLATFORM
        if PLATFORM:
            family = "Qingyun-2 / Mid-360    |    " + family
        self.caption = (
            f"{phase}    |    Pair {cycle.number:02d}    |    {family}   {cycle.layout['layout_seed']}"
            f"    |    {cycle.step * cycle.period:04.1f} / {cycle.horizon * cycle.period:.0f} s"
            "    |    Green = goal    |    Fixed altitude"
        )
        if not self.paused:
            self.header.text = self.caption
        snap = cycle.snapshot()
        for side, slot in zip(SIDES, self.slots):
            outcome = cycle.final.get(side, {})
            state = outcome.get("outcome", "running").upper()
            seconds = outcome.get("steps", cycle.step) * cycle.period
            distance = snap["goal_distance_m"][side]
            detail = ""
            if self.poses:
                valid = int(self.env._policy_obs[slot, 40:].sum().item())
                retreat = int(self.env._outward_ticks[slot].item())
                detail = f"    /    {valid}/36 seen    /    {retreat} retreat ticks"
            self.status[side].text = f"{state}    /    {seconds:.1f} s    /    {distance:.2f} m{detail}"
            line = self.lines[slot]
            set_trace(line, cycle.trails[side], self.altitude)
            if self.poses:
                x, y = snap["positions"][side]
                op = self.poses[slot]
                op.Set(Gf.Vec3d(x, y, self.altitude))
                if cycle.step % 10 == 0 or cycle.complete:
                    pose = op.Get()
                    end = line.GetPointsAttr().Get()[-1]
                    if any(abs(pose[i] - end[i]) > .0011 for i in range(3)):
                        raise RuntimeError("The visible vehicle and its trace disagree.")
