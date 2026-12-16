"""Match a previous guest transfer to a new virtual-goal comparison."""
from hashlib import sha256
import json
from pathlib import Path


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def select_transfer(root, deployed, firmware):
    """Require the current actor and stack. A bundled replay is never a control."""
    folder = root.resolve()
    active = digest(deployed / "study.json")
    selected = json.loads((deployed / "winner.json").read_bytes())
    binary = digest(firmware)
    code = deployed / "Sim"
    stack = {name: digest(code / name) for name in
             ("harness.py", "start.sh", "pace.cc", "observe.cc", "local.xml")}
    adjusted = (code / "feedback.py").read_bytes().replace(
        b"from controller import Tracker", b"from approach import Tracker")
    stack["feedback.py"] = sha256(adjusted).hexdigest()
    for path in sorted(folder.glob("*/Review/Transfer/study.json"), reverse=True):
        capture = path.parents[2] / "transfer"
        try:
            if not path.resolve().is_relative_to(folder) or not capture.resolve().is_relative_to(folder):
                continue
            ref = json.loads(path.read_bytes())
            if not (ref["verified"] and not ref.get("replay") and ref["profile"] == "transfer"
                    and ref["guest_capture"] == str(capture)
                    and ref["isaac_reference_sha256"] == active and ref["winner"] == selected
                    and len(ref["flights"]) == 14):
                continue
            if not all(r["firmware"] == binary and r["stack"] == stack for r in ref["flights"]):
                continue
            if not all(digest(capture / f) == digest(code / f)
                       for f in ("controller.py", "approach.py", "frozen.py", "layouts.json", "actor.json", "actor_v2.json")):
                continue
            if all((path.parent / f).is_file() for f in ("rejected.json", "probes.json")):
                return path
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            continue
    raise SystemExit("No matching local filter capture. Run Ubuntu step 08 before 09, or use 07 for all three groups.")
