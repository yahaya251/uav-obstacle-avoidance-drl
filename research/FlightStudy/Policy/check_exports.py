"""Compare the public actors with saved Isaac Lab trajectories using only CPU geometry."""
import gzip
from hashlib import sha256
import json
from pathlib import Path
import sys

import torch

STUDY = Path(__file__).resolve().parents[1]
REPO = STUDY.parents[1]
sys.path[:0] = [str(REPO / "src"), str(REPO / "isaac_lab")]
from escape_actor import reference_actor, selected_actor
from escape_policy import EscapePolicy
from escape_protocol import DT, HORIZON
from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch

FIXTURES = STUDY / "Fixtures"


def load_inputs():
    hashes = json.loads((FIXTURES / "manifest.json").read_bytes())["files"]

    def read(name):
        raw = (FIXTURES / name).read_bytes()
        if sha256(raw).hexdigest() != hashes[name]:
            raise ValueError(f"Changed fixture: {name}")
        return json.loads(gzip.decompress(raw) if name.endswith(".gz") else raw)

    read("winner.json")
    read("actor_v2.json")
    groups = read("scene-layouts.json.gz")
    if {key: len(rows) for key, rows in groups.items()} != {"paired": 6, "standard": 60, "varied": 40}:
        raise ValueError("Unexpected layout counts")
    layouts = [row for group in groups.values() for row in group]
    rows = read("scene.json.gz")
    expected = {(r["controller"], r["layout_id"]): r for r in rows}
    if len(expected) != len(rows) or len(rows) != 3 * len(layouts):
        raise ValueError("Incomplete or duplicated reference episodes")
    return layouts, expected


@torch.no_grad()
def check_controller(name, checkpoint, layouts, expected):
    count = len(layouts)
    world = PlanarGeometry(layouts, device="cpu")
    if checkpoint is None:
        action = world.apf_action
    else:
        policy = EscapePolicy(checkpoint, "cpu")
        policy.reset(count)
        action = policy.act
    rows = [expected[name, layout["id"]] for layout in layouts]
    position = world.start.clone()
    velocity = torch.zeros_like(position)
    active = torch.ones(count, dtype=torch.bool)
    arrivals = 0
    max_delta = 0.0
    for step in range(1, HORIZON + 1):
        obs, ranges = world.observe(position, velocity)
        velocity, _ = limit_velocity_batch(action(obs), velocity, ranges, DT)
        end = position + velocity * DT
        contact = world.collision(position, end)
        success = ~contact & ((world.goal - end).norm(dim=1) <= CONFIG.goal_radius)
        finished = active & (contact | success | (step == HORIZON))
        for i in finished.nonzero().flatten().tolist():
            row = rows[i]
            result = (step, bool(success[i]), bool(contact[i]), not bool(success[i] or contact[i]))
            if result != tuple(row[k] for k in ("steps", "success", "collision", "timeout")):
                raise ValueError(f"Changed terminal result for {name} on {row['layout_id']}")
            delta = torch.dist(end[i], torch.tensor(row["path"][-1])).item()
            if not 0 <= delta <= 0.001:
                raise ValueError(f"Endpoint differs by more than 1 mm for {name} on {row['layout_id']}")
            max_delta = max(delta, max_delta)
            arrivals += int(success[i])
        active &= ~finished
        if not active.any():
            break
        position = torch.where(active[:, None], end, position)
    print(f"{name}: {count} terminal states and step counts match. "
          f"{arrivals} arrivals, maximum endpoint difference {max_delta:.8f} m.")


def main():
    torch.set_num_threads(1)
    layouts, expected = load_inputs()
    _, actor = selected_actor(FIXTURES)
    for name, model in [("PPO-v1", reference_actor()), ("PPO", actor), ("APF", None)]:
        check_controller(name, model, layouts, expected)
    print("CPU consistency check only. No simulator launched or new measurements added.")


if __name__ == "__main__":
    main()
