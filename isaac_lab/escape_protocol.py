"""Fixed splits, paired reporting and a separate stress test for the U-shaped room."""
import math
import random
import hashlib
import json
from pathlib import Path

SEEDS = (7, 17, 27)
RL_STEPS = 303104
SPLITS = {"train": (0, 200), "validation": (10000, 20), "reference": (30000, 60),
          "fresh": (50000, 60), "stress": (70000, 60),
          "augmented": (20000, 100), "variation": (12000, 40)}
DT = 0.1
HORIZON = 240
BASELINES = ("APF", "Direct", "PPO-original", "PPO-cold-7")
METHODS = BASELINES + tuple(f"{kind}-{seed}" for seed in SEEDS for kind in ("BC", "PPO"))


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stress_layout(seed):
    # The varying depth, opening width, initial gap, translation and heading
    # make these different from merely changing a random start in the old U.
    rng = random.Random(seed)
    half = rng.uniform(1.08, 1.48)
    depth = rng.uniform(2.05, 2.95)
    turn = math.radians(rng.uniform(-15, 15))
    c, s = math.cos(turn), math.sin(turn)
    dx, dy = rng.uniform(-0.2, 0.2), rng.uniform(-0.4, 0.4)
    def pose(x, y):
        return (x*c-y*s+dx, x*s+y*c+dy)
    def barrier(x, y):
        return (*pose(x, y), 0.3)
    back_n = math.ceil(2*half / 0.60)
    side_n = math.ceil(depth / 0.60)
    obstacles = [barrier(0, -half+2*half*i/back_n) for i in range(back_n+1)]
    obstacles += [barrier(-depth*i/side_n, j*half) for i in range(1, side_n+1) for j in (-1,1)]
    return {"id": f"u_stress-{seed}", "layout_seed": seed, "family": "u_stress",
            "start": pose(-depth+rng.uniform(0.4, 1.0), rng.uniform(-.16,.16)),
            "goal": pose(4.1, rng.uniform(-.35,.35)), "obstacles": obstacles,
            "stress": {"heading_deg": math.degrees(turn), "depth_m": depth, "half_width_m": half}}


def layouts(split):
    from uav_nav.benchmark.experiment import FAMILIES, make_layout
    start, n = SPLITS[split]
    return [stress_layout(start+i) if split in ("stress","augmented","variation") else make_layout(start+i, FAMILIES[i % len(FAMILIES)])
            for i in range(n)]


def check_splits(groups):
    seeds, shapes = set(), set()
    for name, group in groups.items():
        if len(group) != SPLITS[name][1]:
            raise ValueError("Split size changed")
        for row in group:
            key = json.dumps([row[k] for k in ("start", "goal", "obstacles")])
            if row["layout_seed"] in seeds or key in shapes:
                raise ValueError("Duplicate layout or seed")
            shapes.add(key)
            seeds.add(row["layout_seed"])


def exit_plane(layout):
    """Projection onto outward axis, 0.50 m beyond both tips. Evaluation only."""
    if layout["family"] not in ("u_trap", "u_stress"):
        return None
    a,b = layout["obstacles"][-2:]
    center = ((a[0]+b[0])/2, (a[1]+b[1])/2)
    vx, vy = a[1]-b[1], b[0]-a[0]
    norm = math.hypot(vx, vy)
    return center, (vx/norm, vy/norm), 0.5


def exited(plane, point):
    center, axis, threshold = plane
    return sum((x-y)*v for x,y,v in zip(point,center,axis,strict=True)) >= threshold


def counts(rows):
    d = {k:sum(int(r[k]) for r in rows) for k in ("success","timeout","collision")}
    if sum(d.values()) != len(rows):
        raise ValueError("Not all episodes accounted for")
    u = [r for r in rows if r["family"] in ("u_trap","u_stress")]
    return dict(n=len(rows), **d, u_n=len(u), u_exit=sum(r["exit_step"] is not None for r in u),
                u_success=sum(r["success"] for r in u), guard_episodes=sum(r["guard_stop_steps"]>0 for r in rows))
