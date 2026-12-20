"""Shared, read-only input contract for the offline scan analyses."""

import hashlib
import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
STUDY = REPO / "research/FlightStudy"
FIXTURES = STUDY / "Fixtures"
LAYOUTS = (
    "open-50000",
    "single_obstacle-50001",
    "corridor-50003",
    "staggered-50012",
    "u_trap-50004",
    "u_trap-50009",
)
METHODS = ("APF", "PPO")

sys.path[:0] = [str(STUDY / "Sim"), str(REPO / "research/CrossSim/Policy")]
try:
    import controller
finally:
    del sys.path[:2]

# Use the same sensing and limiting functions as the selected controller.
frozen = controller.frozen


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_digest(path):
    """Hash source code with LF endings regardless of Git's checkout settings."""
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def load_policy():
    """Bind the archived actor to this offline process and check its provenance."""
    manifest = json.loads((FIXTURES / "manifest.json").read_bytes())
    require(
        manifest["source"] == "study01" and manifest["replay_only"],
        "Unexpected fixture source",
    )
    for name in ("actor_v2.json", "winner.json"):
        require(
            digest(FIXTURES / name) == manifest["files"][name],
            f"Fixture changed: {name}",
        )
    winner = json.loads((FIXTURES / "winner.json").read_bytes())
    require(winner["seed"] == 27, "Expected the selected actor for seed 27")
    controller.HERE = FIXTURES
    controller.actor.cache_clear()
    controller.actor()
    return controller.action


def validate_obs(obs):
    require(
        len(obs) == 40
        and all(math.isfinite(x) for x in obs)
        and all(0 <= x <= 1 for x in obs[:36]),
        "Invalid 40D observation",
    )
