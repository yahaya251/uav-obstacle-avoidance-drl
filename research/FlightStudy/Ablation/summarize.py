"""Recheck every factorial episode and calculate descriptive, paired contrasts."""
from pathlib import Path
import sys,statistics,math,hashlib,json,itertools,csv,io,gzip
from collections import defaultdict,Counter
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"Tools"))
from audit import require,read,sha,load_isaac,STUDY,ROOT,paths,exit_plane,exited,validate
LAB=ROOT/"isaac_lab"
SEEDS=(7,17,27)
VARS=("long1","long2","short1","short2")
STAGES=("BC","PPO")
KEYS=list(itertools.product(VARS,STAGES,SEEDS))
label=lambda c: "-".join(map(str,c))
def output(dest,val,check):
    if check or dest.exists():require(dest.read_bytes()==val,"Changed output "+dest.name)
    else:dest.write_bytes(val)
def table(dest,rows,check):
    fp=io.StringIO()
    w=csv.DictWriter(fp,fieldnames=list(rows[0]))
    w.writeheader();w.writerows(rows)
    output(dest,fp.getvalue().encode("utf8"),check)
def verify(base):
    require(base.parent==STUDY/"Runs","Wrong study location")
    primary=load_isaac(base)
    out=base/"Ablation"
    info=read(out/"manifest.json")
    win=read(base/"winner.json")
    sensitivity=read(base/"sensitivity/manifest.json")
    require(win["scores"]==validate(base) and win["scores"][0]["seed"]==win["seed"],"Frozen policy")
    require(info["status"]=="completed" and info["plan"]==sha(HERE/"Plan.json") and info["fit"]==sha(HERE/"fit.py") and
          info["code"]==sha(HERE/"evaluate.py") and info["selected"]==win["seed"] and info["horizon"]==240 and
          info["bank_sha256"]==sensitivity["bank_sha256"]==sha(base/"isaac/layouts.json"),"Wrong study sources")
    groups=read(base/"isaac/layouts.json")
    bank={s["id"]:(s,k) for k,v in groups.items() for s in v}
    expected={}
    for v,s,x in KEYS:
        folder=(base if v=="short2" else out/v)/f"seed{x}"
        sup=info["supervision"][v]
        meta=read(folder/"training.json")
        require(sha(folder/"training.json")==sup["receipts"][str(x)],"Training receipt changed")
        require(meta["status"]=="completed" and not meta["control"] and meta["seed"]==x and meta["rl_steps"]==303104 and
                len(meta["ppo_curve"])==37 and meta["n_envs"]==64 and meta["epochs"]==136 and meta["teacher_routes"]==300 and
                meta["anchor_updates_per_rollout"]==16 and meta["n_epochs"]==5 and meta["rollout_steps"]==128 and
                meta["examples_sha256"]==sup["sha256"] and meta["examples"]==sup["rows"] and
                meta.get("base_trainer_sha256",meta["source"])==sha(LAB/"escape_train.py") and
                meta["protocol"]==sha(LAB/"escape_protocol.py"),"Training conditions "+label((v,s,x)))
        require(meta["files"]["train-layouts.json"]==sha(base/"seed7/train-layouts.json") and
                meta["files"]["validation-layouts.json"]==sha(base/"seed7/validation-layouts.json"),"Changed layout bank")
        for filename,h in meta["files"].items():require(sha(folder/filename)==h,"Changed "+filename)
        expected[label((v,s,x))]=meta["files"][s.lower()+".zip"]
    require(len(set(x["sha256"] for x in info["supervision"].values()))==4,"Repeated training data")
    require(len(set(expected.values()))==24,"Reused weights")
    require(info["models"]=={k:h for k,h in expected.items() if not k.startswith("short2-")},"Extra models")
    require(expected["short2-PPO-"+str(win["seed"])]==win["model_sha256"],"Winner mismatch")
    require(sensitivity["models"]=={k[7:]:h for k,h in expected.items() if k.startswith("short2-") and h!=win["model_sha256"]},"Reused models")
    def sources(where,manifest,count):
        require(sha(where)==manifest["files"]["episodes.json.gz"],"Trace digest")
        with gzip.open(where) as f:rows=json.load(f)
        require(len(rows)==count,"Trace count")
        return rows
    new=sources(out/"episodes.json.gz",info,1908)
    older=sources(base/"sensitivity/episodes.json.gz",sensitivity,530)
    for r in older:r["controller"]="short2-"+r["controller"]
    selected=[r for r in primary if r["controller"]=="PPO"]
    for r in selected:r["controller"]="short2-PPO-"+str(win["seed"])
    matrix={(r["controller"],r["layout_id"]):r for r in new+older+selected}
    require(len(matrix)==2544 and set(matrix)==set(itertools.product(expected,bank)),"Factorial completeness")
    for (method,key),r in matrix.items():
        layout,split=bank[key]
        path=r["path"]
        require(split==r["split"] and len(path)==r["steps"]+1 and math.dist(path[0],layout["start"])<.0001 and
                abs(paths(path)-r["path_length_m"])<.001,"Path quality")
        last=math.dist(path[-1],layout["goal"])
        require(abs(last-r["goal_distance_m"])<.0001 and r["success"]==(last<=.35 and not r["collision"])
                and (not r["timeout"] or r["steps"]==240) and sum(r[k] for k in ("success","timeout","collision"))==1,"Terminal label")
        plane=exit_plane(layout)
        exit_i=next((i for i,p in enumerate(path) if exited(plane,p)),None) if plane else None
        require(r["exit_step"]==exit_i,"Exit event")
    for method,sub in info["split_counts"].items():
        for key,d in sub.items():
            rows=[matrix[method,w["id"]] for w in groups[key]]
            require(d["n"]==len(rows) and all(d[k]==sum(r[k] for r in rows) for k in ["success","collision","timeout"]),"Outcome discrepancy")
    return groups,matrix,info
def mean(z):return round(statistics.fmean(z),8)
def summarize(base,check):
    groups,m,info=verify(base)
    out=base/"Ablation"
    eligible=[r["id"] for r in groups["varied"] if all(m[label(c),r["id"]]["success"] and
        m[label(c),r["id"]]["exit_step"] is not None for c in KEYS)]
    require(eligible,"All-model complete-case set is empty. Preserve counts, suppress means.")
    params={};detail=[];points=[]
    for c in KEYS:
        tag=label(c)
        d=dict(variant=c[0],stage=c[1],seed=c[2],weighted_examples=info["supervision"][c[0]]["rows"])
        for split in ("standard","varied","paired"):
            rs=[m[tag,w["id"]] for w in groups[split]]
            for k in ("success","collision","timeout"):d[split+"_"+k]=sum(r[k] for r in rs)
        for row in groups["varied"]:
            k=row["id"];r=m[tag,k]
            points.append(dict(method=tag,layout=k,outcome="arrival" if r["success"] else "timeout" if r["timeout"] else "collision",
                    common=k in eligible,exit_s=None if r["exit_step"] is None else r["exit_step"]/10,
                    post_exit_s=(r["steps"]-r["exit_step"])/10 if r["success"] and r["exit_step"] is not None else None,
                    nav_s=r["steps"]/10))
        matched=[m[tag,w] for w in eligible]
        d.update(common_n=len(eligible),mean_exit_s=mean(r["exit_step"]/10 for r in matched),
              mean_post_s=mean((r["steps"]-r["exit_step"])/10 for r in matched),mean_total_s=mean(r["steps"]/10 for r in matched))
        detail.append(d);params[c]=d["mean_post_s"]
    table(out/"cells.csv",detail,check)
    table(out/"varied.csv",points,check)
    report=dict(n_common=len(eligible),common_layouts=eligible,new_runs=1908,reused_records=636,checkpoints=24,
           contrasts_s={},cell_means_s={},experiment="Exploratory comparison on previously evaluated layouts. The selected policy did not change.",
           source_sha256=sha(out/"manifest.json"))
    for v in VARS:
        report["cell_means_s"][v]={s:mean(params[v,s,x] for x in SEEDS) for s in STAGES}
    for name,first in [("long_minus_short",lambda v,s:v.startswith("long")),
                       ("one_minus_two",lambda v,s:v.endswith("1")),
                       ("clone_minus_anchored",lambda v,s:s=="BC")]:
        per=[]
        for x in SEEDS:
            a=mean(params[v,s,x] for v,s in itertools.product(VARS,STAGES) if first(v,s))
            b=mean(params[v,s,x] for v,s in itertools.product(VARS,STAGES) if not first(v,s))
            per.append(round(a-b,8))
        report["contrasts_s"][name]=dict(mean=mean(per),seeds_7_17_27=per)
    output(out/"summary.json",(json.dumps(report,indent=2,allow_nan=False)+"\n").encode("utf8"),check)
    print("Verified 24 checkpoints and 1908 new trajectories. Reused 636 records. Shared varied layouts",len(eligible))
    print(report["cell_means_s"]);print(report["contrasts_s"])
    from all_lab import display
    actors=["long2-PPO-27","short2-PPO-27"]
    actors+=[label(c) for c in KEYS if label(c) not in actors]
    display(out/"Compare.html",check,groups,actors,{(k,t):r for (t,k),r in m.items()},info["selected"],sha(out/"manifest.json"),False,True)
    return groups,m,report
if __name__=="__main__":
    if sys.argv[2] not in ("--check","--build"):raise ValueError("Choose --build or --check")
    summarize(Path(sys.argv[1]).resolve(),sys.argv[2]=="--check")
