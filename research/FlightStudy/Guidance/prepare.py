"""Prepare an explicitly named guest-only controller variant on a copy of the harness."""
from pathlib import Path
import sys,hashlib,json
H=Path(__file__).resolve().parent
P=H.parent
def inputs():
    out={}
    for name in ("feedback.py","batch.py","harness.py"):
        data=(P/"Sim"/name).read_bytes()
        before=b'"PPO-v1")'
        if data.count(before)!=1:raise ValueError("Unexpected algorithm declaration "+name)
        data=data.replace(before,b'"PPO-v1","APF-VG")')
        if name=="feedback.py":
            key=b"from controller import Tracker"
            if data.count(key)!=1:raise ValueError("Unexpected controller")
            data=data.replace(key,b"from detour import Tracker")
        out[name]=data
    return out
def sig(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def plan():
    return {p.name:sig(p) for p in [H/"detour.py",H/"Plan.json",H/"prepare.py",P/"Sim/approach.py",P/"Sim/controller.py"]}
if __name__=="__main__":
    target=Path(sys.argv[1]).resolve()
    if target.parent.name!="Guidance" or target.parents[2]!=P/"Runs":raise ValueError("Expected a separate guidance study folder")
    for fname,data in inputs().items():
        with (target/fname).open("xb") as f:f.write(data)
    with (target/"variant.json").open("x") as f:json.dump(plan(),f,indent=2)
