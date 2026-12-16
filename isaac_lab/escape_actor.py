"""Validate exported policy provenance without importing Kit, SB3 or torch."""
from hashlib import sha256
import json
from pathlib import Path
import re


REFERENCE_SHA256 = "43413b9bbf4319137caf0a8b7885e466fdb4c0dff906f884f8fe8abc8848378f"
REFERENCE_MODEL = "20178381a8d512313242c880c2f07ef2263ed0cd54624fb104f5623db3c03666"
LAYOUT_SHA256 = "fa41e3e391b7b3d67f55fe8cf0305ca133177c8e6bdae1a8a5d3d4f687f3121b"
CROSS = Path(__file__).resolve().parents[1] / "research/CrossSim/Policy"


def checked_json(file, expected):
    raw = file.read_bytes()
    if sha256(raw).hexdigest() != expected:
        raise ValueError(f"Changed simulator input: {file.name}")
    return json.loads(raw)


def check_origin(data, seed, model_sha256):
    if (type(seed) is not int or seed not in (7, 17, 27) or data["seed"] != seed
            or not re.fullmatch("[0-9a-f]{64}", model_sha256)
            or data["source_sha256"] != model_sha256):
        raise ValueError("Policy seed or original model digest does not match the selection")


def reference_actor():
    file = CROSS / "actor.json"
    check_origin(checked_json(file, REFERENCE_SHA256), 7, REFERENCE_MODEL)
    return file


def selected_actor(study):
    """Resolve either a portable JSON pair or an export from local training."""
    winner = json.loads((study / "winner.json").read_bytes())
    file = study / "actor_v2.json"
    check_origin(checked_json(file, winner["actor_sha256"]), winner["seed"], winner["model_sha256"])
    archive = study / f"seed{winner['seed']}/ppo.zip"
    if archive.exists() and sha256(archive.read_bytes()).hexdigest() != winner["model_sha256"]:
        raise ValueError("Local PPO archive differs from the selected model")
    return winner, file
