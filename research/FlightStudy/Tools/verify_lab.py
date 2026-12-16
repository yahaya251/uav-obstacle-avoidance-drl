"""Offline validation of the Isaac evaluation and selected policy."""
from pathlib import Path
import sys,json
sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit import read,sha,validate,load_isaac,require,STUDY
base=Path(sys.argv[1]).resolve()
winner=read(base/"winner.json")
from audit import verify_selection
verify_selection(base,winner)
if "scores" not in winner:
    load_isaac(base)
    print("Verified the exported actor and recorded Isaac Lab evaluation inputs. Training archives are separate.")
    raise SystemExit(0)
episodes=load_isaac(base)
for method,groups in read(base/"isaac/manifest.json")["split_counts"].items():
    for split,d in groups.items():
        batch=[r for r in episodes if r["controller"]==method and r["split"]==split]
        require(d["n"]==len(batch) and all(d[k]==sum(r[k] for r in batch) for k in ["success","collision","timeout"]),"Outcomes")
print("Verified Isaac Lab, %d episodes and PPO seed %d"%(len(episodes),winner["seed"]))

if (base/"sensitivity").is_dir():
    import gzip,math
    from audit import paths,exit_plane,exited
    s=base/"sensitivity"
    m=read(s/"manifest.json")
    require(m["status"]=="completed" and m["code"]==sha(STUDY/"Policy/sensitivity.py") and
            m["files"]["episodes.json.gz"]==sha(s/"episodes.json.gz") and
            m["bank_sha256"]==sha(base/"isaac/layouts.json") and m["selected"]==winner["seed"],"Secondary provenance")
    groups=read(base/"isaac/layouts.json")
    bank={r["id"]:(r,k) for k,rows in groups.items() for r in rows}
    expected={k.upper()+"-"+str(x):sha(base/f"seed{x}/{k}.zip") for k in ["bc","ppo"] for x in [7,17,27]
               if k=="bc" or x!=winner["seed"]}
    require(m["models"]==expected,"Supplementary weights")
    with gzip.open(s/"episodes.json.gz") as fp:extra=json.load(fp)
    require(len(extra)==530 and {(r["controller"],r["layout_id"]) for r in extra}==
            {(k,t) for k in expected for t in bank},"Incomplete secondary matrix")
    for rec in extra:
        layout,k=bank[rec["layout_id"]]
        path=rec["path"]
        require(k==rec["split"] and len(path)==rec["steps"]+1 and math.dist(path[0],layout["start"])<.0001 and
                abs(paths(path)-rec["path_length_m"])<.001,"Supplementary path")
        goal=math.dist(path[-1],layout["goal"])
        require(abs(goal-rec["goal_distance_m"])<.0001 and rec["success"]==(goal<=.35 and not rec["collision"])
                and (not rec["timeout"] or rec["steps"]==240),"Secondary terminal")
        plane=exit_plane(layout)
        exit_i=next((i for i,p in enumerate(path) if exited(plane,p)),None) if plane else None
        require(exit_i==rec["exit_step"],"Secondary exit")
    for method,groups in m["split_counts"].items():
        for split,d in groups.items():
            batch=[r for r in extra if r["controller"]==method and r["split"]==split]
            require(d["n"]==len(batch) and all(d[k]==sum(r[k] for r in batch) for k in ["success","collision","timeout"]),"Secondary outcomes")
    print("Verified 530 additional episodes. No repeated actor in the secondary study.")
