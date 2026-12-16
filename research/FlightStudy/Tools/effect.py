"""Descriptive paired timings, separated by evaluation stratum."""
from pathlib import Path
import sys,csv,json,gzip,statistics,math
import numpy as np

def compute(base):
    rows=json.load(gzip.open(base/"isaac/episodes.json.gz"))
    ref={(x["layout_id"],x["controller"]):x for x in rows}
    table=[]
    for r in rows:
        if r["controller"]!="PPO" or r["exit_step"] is None:continue
        old=ref[r["layout_id"],"PPO-v1"]
        if not old["success"] or not r["success"] or old["exit_step"] is None:continue
        t1=old["steps"]-old["exit_step"]
        t2=r["steps"]-r["exit_step"]
        table.append(dict(split=r["split"],layout=r["layout_id"],prior_exit_s=old["exit_step"]/10,
            new_exit_s=r["exit_step"]/10,prior_post_exit_s=t1/10,new_post_exit_s=t2/10,saving_s=(t1-t2)/10,
            prior_arrival_s=old["steps"]/10,new_arrival_s=r["steps"]/10))
    groups={}
    for k in ("standard","varied","paired"):
        entries=[x for x in table if x["split"]==k]
        diff=np.array([x["saving_s"] for x in entries])
        grades=dict(n=len(entries),faster=int((diff>0).sum()),same=int((diff==0).sum()),slower=int((diff<0).sum()),
            mean_prior=statistics.mean(x["prior_post_exit_s"] for x in entries),
            mean_new=statistics.mean(x["new_post_exit_s"] for x in entries),
            mean_saving=round(float(diff.mean()),6),median_saving=round(float(np.median(diff)),6))
        if k=="varied":
            # Resample layout pairs within the named generator. No uncertainty
            # interval is claimed for the tiny hand-picked PX4 layout set.
            rng=np.random.default_rng(20261215)
            boot=rng.choice(diff,size=(20000,len(diff)),replace=True).mean(axis=1)
            grades["paired_bootstrap_95_s"]=[round(float(v),5) for v in np.quantile(boot,[.025,.975])]
        groups[k]=grades
    return groups,table

def report(base):
    groups,table=compute(base)
    with (base/"isaac_post_exit.csv").open("w",newline="") as fp:
        w=csv.DictWriter(fp,fieldnames=list(table[0]))
        w.writeheader()
        w.writerows(table)
    (base/"isaac_post_exit.json").write_text(json.dumps(groups,indent=2)+"\n")
    print(json.dumps(groups,indent=2))

if __name__=="__main__":report(Path(sys.argv[1]).resolve())
