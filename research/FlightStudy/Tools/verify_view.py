"""Confirm that the standalone viewers contain the recorded data without edits."""
from pathlib import Path
import sys,json,csv
sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit import require,sha,read,STUDY
from publish import encode
transfer="--transfer" in sys.argv
study_dir=Path(sys.argv[1]).resolve()
b=study_dir/"Transfer" if transfer else study_dir
data=read(b/"study.json")
pairs=read(b/"pairs.json")
require(pairs["profile"]==data["profile"] and pairs["verified"] and data["layouts"]==pairs["layouts"] and len(pairs["flights"])==12,"Gazebo display layout")
for f,g in zip((x for x in data["flights"] if x["method"]!="PPO-v1"),pairs["flights"],strict=True):
    require(all(f[k]==g[k] for k in ("layout","method","outcome","nav_s","integration_pass","disarm_s")) and g["trace"]==[p[:4]+[p[-1]] for p in f["trace"]],"Flight display")
for f in data["flights"]:f.pop("files")
data.update(name=study_dir.name,linked=transfer or (study_dir/"Transfer/study.json").is_file(),digest=sha(b/"study.json"),rejected=read(b/"rejected.json"),probes=read(b/"probes.json"))
from audit import exit_plane,BANK
data["planes"]={k:exit_plane(v) for k,v in BANK.items()}
original=(STUDY/"Display/compare.html.in").read_text(encoding="utf-8")
require((b/"Compare.html").read_text(encoding="utf-8")==original.replace("@STUDY@",encode(data)),"Browser comparison mismatch")
with (b/"metrics.csv").open(newline="") as fp:
    for r,f in zip(csv.DictReader(fp),data["flights"],strict=True):
        require(all(("" if f[k] is None else str(f[k]))==v for k,v in r.items()),"Metric mismatch")
if transfer:print("Verified additional speed-filter views and metrics");raise SystemExit(0)
from effect import compute
groups,table=compute(b)
require(groups==read(b/"isaac_post_exit.json"),"Isaac paired timing table")
with (b/"isaac_post_exit.csv").open(newline="") as fp:
    for r,f in zip(csv.DictReader(fp),table,strict=True):
        require({k:str(v) for k,v in f.items()}==r,"Paired timing mismatch")
print("Verified both motion viewers and the tabular exports")
