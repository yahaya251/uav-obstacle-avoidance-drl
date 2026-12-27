"""Paired Isaac Lab playback protocol. This module does not require Kit or a GPU."""
from datetime import datetime, timezone
import json
from math import dist, isfinite
from pathlib import Path
import time


# Select by seed and family only. The controller receives neither.
SCHEDULE = (
    (60004, "u_trap"), (60002, "staggered"),
    (60009, "u_trap"), (60003, "corridor"),
    (60014, "u_trap"), (60001, "single_obstacle"),
    (60019, "u_trap"), (60000, "open"),
)
# Isaac Lab 3.0 uses a 4x4 grid ordered by decreasing east, then increasing north.
# With an overhead camera facing north, each tuple is (left APF, right PPO).
PAIRS = ((4, 0), (5, 1), (6, 2), (7, 3), (12, 8), (13, 9), (14, 10), (15, 11))
SIDES = ("APF", "PPO")
OUTCOMES = ("success", "collision", "timeout")


def ordered_layouts(make_layout, schedule=SCHEDULE):
    slots = [None] * (2 * len(PAIRS))
    for pair, (seed, family) in zip(PAIRS, schedule, strict=True):
        layout = make_layout(seed, family)
        for i in pair:
            if slots[i] is not None:
                raise ValueError("A slot cannot belong to two pairs.")
            slots[i] = layout
    return tuple(slots)


def check_left_right(origins, active_pairs=PAIRS):
    for left, right in active_pairs:
        x, y, z = origins[left]
        a, b, c = origins[right]
        if not (a - x > 12.0 and abs(y - b) < 1e-4 and abs(z - c) < 1e-4):
            raise ValueError("Isaac scene order changed. Cannot label the two arenas reliably.")


def now():
    return datetime.now(timezone.utc).isoformat()


def save_json(path, data):
    pending = path.with_suffix(".tmp")
    pending.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    for retry in range(5):
        try:
            pending.replace(path)
            return
        except PermissionError:
            if retry == 4:
                raise
            time.sleep(0.025)


class Cycle:
    """Record first terminal states only. A finished slot is never scored twice."""

    def __init__(self, number, layout, period, horizon):
        self.number, self.layout = number, layout
        self.period, self.horizon = period, horizon
        self.step = 0
        self.trails = {side: [tuple(layout["start"])] for side in SIDES}
        self.final = {}
        self.moved = set()

    @property
    def complete(self):
        return len(self.final) == len(SIDES)

    def accept(self, positions, metrics, done):
        """Read the first outcome from each side, including its exact displayed pose."""
        if self.complete or self.step >= self.horizon:
            raise RuntimeError("No further step is allowed in this cycle.")
        self.step += 1
        messages = []
        for side, point, row, ended in zip(SIDES, positions, metrics, done, strict=True):
            point = tuple(point)
            if len(point) != 2 or not all(isfinite(x) for x in point):
                raise RuntimeError("Invalid position in the live scene.")
            if side in self.final:
                if dist(point, self.trails[side][-1]) > 1e-5:
                    raise RuntimeError("A terminal pose moved before the paired reset.")
                continue
            self.trails[side].append(point)
            if side not in self.moved and dist(point, self.layout["start"]) > 0.05:
                self.moved.add(side)
                messages.append({"event": "movement", "controller": side, "position": point})
            flags = [k for k in OUTCOMES if row[k]]
            if int(row["steps"]) != self.step or len(flags) != int(ended):
                raise RuntimeError("Inconsistent Isaac Lab outcome or episode clock.")
            if row["timeout"] and self.step != self.horizon:
                raise RuntimeError("A side timed out before its configured horizon.")
            if ended:
                measured = sum(dist(a, b) for a, b in zip(self.trails[side], self.trails[side][1:]))
                if abs(measured - row["path_length_m"]) > 1e-3:
                    raise RuntimeError("Rendered trace disagrees with the episode path.")
                if abs(dist(point, self.layout["goal"]) - row["goal_distance_m"]) > 1e-4:
                    raise RuntimeError("Terminal pose disagrees with the recorded goal distance.")
                self.final[side] = {**row, "outcome": flags[0], "position": point}
                messages.append({"event": "terminal", "controller": side, **self.final[side]})
        if self.step == self.horizon and not self.complete:
            raise RuntimeError("Missing terminal outcome.")
        return messages

    def snapshot(self):
        positions = {side: trail[-1] for side, trail in self.trails.items()}
        return {"cycle": self.number, "layout_id": self.layout["id"], "step": self.step,
                "sim_s": round(self.step * self.period, 3), "positions": positions,
                "goal_distance_m": {side: dist(pos, self.layout["goal"]) for side, pos in positions.items()},
                "moved": sorted(self.moved), "outcomes": dict(self.final), "complete": self.complete}


class Recorder:
    """Keep the last cycle and an append-only event history without pooling repeat trials."""

    def __init__(self, output: Path):
        self.output = output

    def emit(self, cycle, event, **values):
        record = {"time_utc": now(), "cycle": cycle.number, "layout_id": cycle.layout["id"],
                  "at_step": cycle.step, "event": event, **values}
        with (self.output / "events.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, allow_nan=False) + "\n")

    def reset(self, cycle, slots, positions):
        if any(dist(x, cycle.layout["start"]) > 1e-5 for x in positions):
            raise RuntimeError("Paired scene did not reset to the common start.")
        self.emit(cycle, "reset", slots=slots, positions=positions, verified=True)
        save_json(self.output / "latest.json", cycle.snapshot())

    def finish(self, cycle):
        if not cycle.complete:
            raise RuntimeError("Only completed pairs may be recorded as complete.")
        snap = cycle.snapshot()
        self.emit(cycle, "completed", outcomes=cycle.final)
        save_json(self.output / "results.json", {
            "scope": "Most recent live demonstration pair only. Repeated layouts are not independent tests.",
            "last_completed": snap, "trajectories": cycle.trails,
        })
