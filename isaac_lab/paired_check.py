#!/usr/bin/env python3
"""Read-only audit of paired Isaac Lab demo cycles, including a running GUI session."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "src")]
from paired_core import OUTCOMES, PAIRS, SCHEDULE, SIDES
from uav_nav.core import Config

CFG = Config()
HORIZON, DT = 240, 0.1


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def verify_group(number, events, layouts, active_pairs=PAIRS, schedule=SCHEDULE):
    slots = active_pairs[(number - 1) % len(active_pairs)]
    seed, family = schedule[(number - 1) % len(active_pairs)]
    left, right = (layouts[i] for i in slots)
    require(left == right and left["layout_seed"] == seed and left["family"] == family,
            f"Cycle {number} has unmatched or out-of-order arenas.")
    require(len(events) >= 4, "Missing cycle events.")
    reset, *middle, end = events
    require(all(e["cycle"] == number and e["layout_id"] == left["id"] for e in events),
            "Cycle identity changed.")
    require(reset["event"] == "reset" and reset["verified"] is True and reset["at_step"] == 0,
            "Missing verified cycle reset.")
    require(tuple(reset["slots"]) == slots and len(reset["positions"]) == 2
            and all(math.dist(x, left["start"]) < 1e-5 for x in reset["positions"]),
            "Unexpected starting position or slot.")
    require(end["event"] == "completed" and set(end["outcomes"]) == set(SIDES),
            "The cycle has no final pair.")
    moved = set()
    terminal = {}
    previous = 1
    for e in middle:
        side, step = e["controller"], e["at_step"]
        require(side in SIDES and side not in terminal and previous <= step <= HORIZON,
                "Out-of-order event or an event after a terminal pose.")
        previous = step
        pos = e["position"]
        displacement = math.dist(pos, left["start"])
        require(displacement <= CFG.max_speed * step * DT + 1e-4, "Impossible displacement.")
        if e["event"] == "movement":
            require(side not in moved and displacement > 0.05, "Missing or duplicated motion.")
            moved.add(side)
            continue
        require(e["event"] == "terminal" and e["steps"] == step, "Missing terminal step.")
        active = [k for k in OUTCOMES if e[k]]
        require(active == [e["outcome"]] and (not e["timeout"] or step == HORIZON),
                "Invalid terminal status.")
        require(abs(math.dist(pos, left["goal"]) - e["goal_distance_m"]) < 1e-4 and
                (e["collision"] or (e["goal_distance_m"] <= CFG.goal_radius) == e["success"]),
                "Inconsistent goal distance.")
        require(displacement <= e["path_length_m"] + 1e-4 and
                e["path_length_m"] <= step * DT * CFG.max_speed + 1e-4, "Invalid travel distance.")
        require(all(e[k] == v for k, v in end["outcomes"][side].items()),
                "Paired summary disagrees with terminal event.")
        terminal[side] = e
    require(moved == set(SIDES) == set(terminal), "Both sides must move and then terminate.")
    require(previous == end["at_step"], "Pair did not finish at the last terminal step.")
    return end


def check_trace(result, end, layout):
    snap = result["last_completed"]
    require(snap["complete"] is True and snap["cycle"] == end["cycle"]
            and snap["layout_id"] == end["layout_id"] and snap["outcomes"] == end["outcomes"]
            and snap["step"] == end["at_step"], "Last paired snapshot differs from events.")
    for side in SIDES:
        row, path = snap["outcomes"][side], result["trajectories"][side]
        require(len(path) == row["steps"] + 1 and path[0] == layout["start"]
                and path[-1] == row["position"] == snap["positions"][side],
                "Terminal position differs from the rendered trajectory.")
        moves = [math.dist(a, b) for a, b in zip(path, path[1:])]
        require(max(moves) <= CFG.max_speed * DT + 1e-5 and
                abs(math.fsum(moves) - row["path_length_m"]) <= 1e-3, "Invalid trajectory lengths.")


def audit(output, checkpoint, minimum, *, active_pairs=PAIRS, schedule=SCHEDULE):
    def read(name):
        return json.loads((output / name).read_text(encoding="utf-8"))

    require(len(active_pairs) == len(schedule) > 0, "Mismatched display schedule.")
    manifest = read("manifest.json")
    require(manifest["status"] in ("running", "completed", "closed"), "Demo did not start cleanly.")
    require(manifest["period_s"] == DT and manifest["horizon"] == HORIZON, "Unexpected motion contract.")
    require(manifest["checkpoint_sha256"] == sha256(checkpoint.read_bytes()).hexdigest(),
            "Different PPO archive or exported policy loaded.")
    require(manifest["left"] == "APF" and "PPO" in manifest["right"], "Wrong controller labels.")
    for name, digest in manifest["source_sha256"].items():
        path = (HERE / name).resolve()
        require(path.is_relative_to(HERE) and sha256(path.read_bytes()).hexdigest() == digest,
                f"Implementation changed since launch: {name}")
    layouts = read("layouts.json")
    expected = 36 if len(active_pairs) == 9 else 2 * len(PAIRS)
    slots = [i for pair in active_pairs for i in pair]
    require(len(layouts) == expected and len(set(slots)) == len(slots) and
            all(0 <= i < expected for i in slots), "Unexpected scene count or pair slots.")
    # Pin an atomically published result *before* reading the stream. A GUI can
    # already be writing a partial following cycle. Ignore events after this result.
    result = read("results.json")
    n = result["last_completed"]["cycle"]
    require(n >= minimum > 0, f"Only {n} full cycles are available. Expected at least {minimum}.")
    if manifest["status"] == "completed":
        require(n == manifest["completed_cycles"] == manifest["requested_cycles"],
                "The bounded run did not complete its requested cycle count.")
    groups, current = [], []
    with (output / "events.jsonl").open(encoding="utf-8") as records:
        for line in records:
            current.append(json.loads(line))
            if current[-1]["event"] == "completed":
                groups.append(verify_group(len(groups) + 1, current, layouts, active_pairs, schedule))
                current = []
                if len(groups) == n:
                    break
    require(len(groups) == n, "The completion history is incomplete.")
    check_trace(result, groups[-1], layouts[active_pairs[(n - 1) % len(active_pairs)][0]])
    return {
        "passed": True, "headless": manifest["headless"], "status_at_read": manifest["status"],
        "verified_pairs": n, "distinct_layouts": len({e["layout_id"] for e in groups}),
        "verified_resets": n, "verified_motion_events": 2*n, "verified_terminal_states": 2*n,
        "verified_last_trajectories": 2, "checkpoint_sha256": manifest["checkpoint_sha256"],
        "scope": "Demonstration records only. The event audit cannot verify the GUI pixels.",
        "first_rotation": [{"cycle": e["cycle"], "layout": e["layout_id"],
                            **{s: e["outcomes"][s]["outcome"] for s in SIDES}} for e in groups[:len(active_pairs)]],
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--min-cycles", type=int, default=1)
    args = parser.parse_args()
    print(json.dumps(audit(args.output, args.checkpoint, args.min_cycles), indent=2))
