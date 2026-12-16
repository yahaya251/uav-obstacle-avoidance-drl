"""Self-contained replay for all Isaac Lab evaluations, including sensitivity checkpoints."""
import argparse,gzip,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit import load_isaac,read,require,sha,STUDY,exit_plane
def build(base,check):
    require(base.parent==STUDY/"Runs","Unrecognised location")
    primary=load_isaac(base)
    bank=read(base/"isaac/layouts.json")
    seed=read(base/"winner.json")["seed"]
    actors=["APF","PPO","PPO-v1"]
    records=primary.copy()
    second=base/"sensitivity"
    if (second/"manifest.json").exists():
        info=read(second/"manifest.json")
        require(sha(second/"episodes.json.gz")==info["files"]["episodes.json.gz"] and info["bank_sha256"]==sha(base/"isaac/layouts.json") and info["selected"]==seed,"Wrong checkpoints")
        with gzip.open(second/"episodes.json.gz") as fp:records+=json.load(fp)
        actors+=sorted(info["models"])
    matrix={(r["layout_id"],r["controller"]):r for r in records}
    require(len(records)==len(matrix)==106*len(actors),"Reused or missing episode")
    display(base/"Isaac-All.html",check,bank,actors,matrix,seed,sha(base/"isaac/episodes.json.gz"),(base/"study.json").is_file())
def display(dest,check,bank,actors,matrix,seed,digest,linked,factorial=False,holdout=False):
    items=[]
    for split,group in bank.items():
        for item in group:
            series=[]
            for m in actors:
                r=matrix[(item["id"],m)]
                require(len(r["path"])==r["steps"]+1 and r["split"]==split,"Trace length or split")
                require(sum(r[k] for k in ("success","timeout","collision"))==1,"Terminal result")
                series.append(dict(path=r["path"],exit=r["exit_step"],outcome="arrival" if r["success"] else "timeout" if r["timeout"] else "collision",
                                  length=r["path_length_m"],clearance=r["min_clearance_m"],guards=r["guard_stop_steps"]))
            items.append(dict(layout=item,split=split,plane=exit_plane(item),traces=series))
    data=dict(linked=linked,factorial=factorial,actors=actors,layouts=items,seed=seed,total=len(matrix),digest=digest)
    template=(STUDY/"Display/all.html.in").read_text("utf8")
    if holdout:
        require(len(bank["standard"])==100 and len(bank["varied"])==80 and len(actors)==4,"Unexpected holdout")
        template=template.replace("all:'All 106',paired:'Diagnostic 6',standard:'Standard 60',varied:'Varied U 40'","all:'All 180',standard:'Standard 100',varied:'Varied U 80'")
        template=template.replace("106 layouts","180 layouts").replace("Obstacle avoidance across 180 layouts","New layouts under a shared speed filter")
        template=template.replace("m.replace('-',' · ');","m==='APF-VG'?'APF-VG':m.replace('-',' · ');")
        template=template.replace("db.factorial?'Factorial':+p.pick.value>2?'Sensitivity':'Primary'","'Filtered'")
        template=template.replace("const hash=new URLSearchParams", """$('scope').textContent='New layouts after model selection. The same approach-speed filter acts on every method in fixed-height Isaac Lab. These are kinematic episodes. No PX4 position reference or rotor contact model is used. ';
 $('scope').insertAdjacentHTML('beforeend','<a href="cases.csv">Outcomes</a> &nbsp; <a href="summary.json">Paired times</a> &nbsp; <a href="../Isaac-All.html">Primary test</a>');
const hash=new URLSearchParams""")
    require(template.count("@LAB@")==1,"Missing template key")
    text=template.replace("@LAB@",json.dumps(data,allow_nan=False,separators=(",",":")).replace("<","\\u003c"))
    if check:
        require(dest.read_text(encoding="utf8")==text,"Isaac replay or data changed")
    else:dest.write_text(text,encoding="utf8")
    print("Verified" if check else "Created",dest.name,"with",len(items),"layouts and",len(matrix),"complete Isaac Lab trajectories")
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("study",type=Path)
    p.add_argument("--check",action="store_true")
    a=p.parse_args()
    build(a.study.resolve(),a.check)
