"""List valid first attempts and deferred cases without picking favourable outcomes."""
from pathlib import Path
import sys,json
sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit import ORDER,STUDY,inspect,impact_candidate,read,sha
base=Path(sys.argv[1]).resolve()
if base.parent!=Path(__file__).resolve().parents[1]/"Runs":raise ValueError("Expected study folder")
plan=[k+"+"+m for k in ORDER for m in ("APF","PPO")]+[k+"+PPO-v1" for k in ORDER[-2:]]
transfer="--transfer" in sys.argv
index=base/"Transfer" if transfer else base
good={}
invalid=[]
incidents=[]
probes=[]
def check_world(digest):
    if "--missing" in sys.argv and digest!=sha(STUDY/"Sim/harness.py"):
        raise ValueError("Gazebo world generator changed. Preserve the earlier captures and use a new study name.")
if transfer and (base/"study.json").exists():
    check_world(read(base/"study.json")["flights"][0]["stack"]["harness.py"])
for batch in sorted(index.iterdir(),key=lambda x:x.stat().st_mtime):
    if not batch.is_dir() or not (batch/"jobs.json").is_file():continue
    for name in json.loads((batch/"jobs.json").read_bytes()):
        if name not in plan:raise ValueError(name)
        path=batch/name
        if not (path/"status.json").is_file():continue
        tag=path.relative_to(base).as_posix()
        accepted=json.loads((path/"status.json").read_bytes())["accepted"]
        if not transfer and batch.name in ("pilot","primary","recovery","prewarm") and base.name=="study01":
            probes.append(dict(path=tag,valid_at_capture=accepted))
            continue
        session=path/"capture/session.json"
        if session.is_file():
            check_world(read(session)["files"]["harness.py"])
        if not accepted:
            invalid.append(tag)
            if not impact_candidate(path):continue
            incidents.append(tag)
        if name in good:raise ValueError("Duplicate valid flight "+tag)
        v=inspect(path,base)
        if v["profile"]!=("transfer" if transfer else "registered"):raise ValueError("Unexpected filter")
        if name!=v["layout"]+"+"+v["method"]:raise ValueError("Case identifier")
        good[name]=tag
missing=[k for k in plan if k not in good]
if "--missing" in sys.argv:
    print(",".join(missing))
else:
    print("Rejected attempts",invalid)
    if missing:raise RuntimeError("Outstanding measurements "+str(missing))
    observations=[good[k] for k in plan]
    complete=[t for t in observations if t not in invalid]
    physical=[t for t in observations if t in incidents]
    if "--classify" in sys.argv:
        print("Observed",len(observations),"complete",len(complete),"physical recovery failures",physical)
        raise SystemExit(0)
    for file,data in [("observations.json",observations),("accepted.json",complete),("incidents.json",physical),("rejected.json",invalid),("probes.json",probes)]:
        out=index/file
        if out.exists():
            if json.loads(out.read_bytes())!=data:raise RuntimeError("Changed selection in a frozen study")
        else:out.write_text(json.dumps(data,indent=2)+"\n",encoding="ascii")
    print("Navigation observations",len(observations),"complete integrations",len(complete),"physical recovery failures",physical)
