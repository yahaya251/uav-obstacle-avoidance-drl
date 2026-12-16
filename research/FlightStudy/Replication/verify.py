"""Verify terminal states, time alignment, every velocity step and paired statistics."""
from pathlib import Path
import sys,math,csv,io,json,gzip,statistics
sys.path.insert(0,str(Path(__file__).resolve().parent))
from sample import P,HERE,read,require,freeze,counts,sha,METHODS,DT,HORIZON
from escape_protocol import exited,exit_plane
sys.path.insert(0,str(P/"Tools"))
def check(base,mode):
    d=base/"Replication"
    require((d/"lock.json").exists(),"No sample lock")
    groups,info=freeze(base)
    config=read(d/"manifest.json")
    require(config["status"]=="complete" and config["source"]==sha(d/"lock.json")
            and config["episodes"]==sha(d/"episodes.json.gz"),"Acquisition identity")
    with gzip.open(d/"episodes.json.gz") as f:rows=json.load(f)
    G={v["id"]:(v,k) for k,ls in groups.items() for v in ls}
    M={(r["layout_id"],r["controller"]):r for r in rows}
    require(len(rows)==len(M)==720 and set(M)=={(k,m) for k in G for m in METHODS},"Unbalanced holdout")
    def put(name,value):
        p=d/name
        if mode=="--build":p.write_bytes(value)
        require(p.read_bytes()==value,"Changed holdout result "+name)
    detail=[]
    observed=0;worst=0.
    for (key,m),r in M.items():
        l,tag=G[key]
        path=r["path"]
        require(r["family"]==l["family"] and l["layout_seed"]==r["layout_seed"] and r["split"]==tag,"Wrong split")
        require(len(path)==len(r["velocity"])+1==r["steps"]+1 and 0<r["steps"]<=HORIZON,"Wrong trace length")
        require(math.dist(path[0],l["start"])<.0001 and
                abs(math.dist(path[-1],l["goal"])-r["goal_distance_m"])<.0001,"Wrong initial or terminal pose")
        arrived=math.dist(path[-1],l["goal"])<=.35
        require(arrived==r["success"] and sum(r[k] for k in ("success","collision","timeout"))==1
                and (not r["timeout"] or r["steps"]==HORIZON),"Terminal label")
        plane=exit_plane(l)
        out=next((i for i,p in enumerate(path) if exited(plane,p)),None) if plane else None
        require(out==r["exit_step"],"Wrong exit time")
        changed=0;length=0.
        for i,(x,y,u,v) in enumerate(r["velocity"]):
            pos=path[i];after=path[i+1]
            require(math.dist(pos,l["goal"])>.35-1e-6 and math.hypot(x,y)<=1.00001 and
                   math.hypot(u,v)<=math.hypot(x,y)+1e-5,"Premature terminal event or speed mismatch")
            error=math.dist([pos[0]+u*DT,pos[1]+v*DT],after)
            require(error<1e-6,"Velocity integration failure")
            worst=max(worst,error);observed+=1
            length+=math.dist(pos,after)
            changed+=math.hypot(x-u,y-v)>1e-6
        require(abs(length-r["path_length_m"])<.001,"Path length mismatch")
        detail.append(dict(layout=key,split=tag,family=r["family"],method=m,
            outcome="success" if arrived else "collision" if r["collision"] else "timeout",
            nav_s=r["steps"]/10,exit_s=out/10 if out else None,
            after_s=(r["steps"]-out)/10 if arrived and out else None,projection_steps=changed,
            clearance_m=round(r["min_clearance_m"],6),length_m=round(length,6)))
    buf=io.StringIO(newline="")
    writer=csv.DictWriter(buf,fieldnames=list(detail[0]))
    writer.writeheader();writer.writerows(detail);put("cases.csv",buf.getvalue().encode())
    count={m:{s:counts([M[v["id"],m] for v in group]) for s,group in groups.items()} for m in METHODS}
    require(count==config["counts"],"Manifest totals")
    families={f:{m:counts([M[v["id"],m] for v in groups["standard"] if v["family"]==f]) for m in METHODS}
              for f in sorted(set(v["family"] for v in groups["standard"]))}
    def pair(key,a,b,after=False):
        vals={};excluded=[]
        for v in groups[key]:
            k=v["id"];l=M[k,a];r=M[k,b]
            if not l["success"] or not r["success"] or (after and (l["exit_step"] is None or r["exit_step"] is None)):
                excluded.append(k);continue
            diff=l["steps"]-r["steps"]
            if after:diff+=r["exit_step"]-l["exit_step"]
            vals[k]=diff/10
        values=list(vals.values())
        return dict(first=a,second=b,measure="post_exit_s" if after else "nav_s",n=len(vals),excluded=excluded,
                    first_faster=sum(v<0 for v in values),ties=values.count(0),second_faster=sum(v>0 for v in values),
                    mean_first_minus_second_s=round(statistics.fmean(values),8) if values else None,
                    by_layout=vals)
    contrasts={"standard":pair("standard","APF-VG","PPO"),"varied":pair("varied","APF-VG","PPO"),
               "post_exit":pair("varied","PPO-v1","PPO",True)}
    summary=dict(episodes=720,unique_layouts=180,counts=count,families=families,contrasts=contrasts,steps=observed,
                 max_step_residual_m=worst,source_sha256=sha(d/"manifest.json"))
    put("summary.json",(json.dumps(summary,indent=2,allow_nan=False)+"\n").encode())
    from all_lab import display
    display(d/"Compare.html",mode=="--check",groups,["APF-VG","PPO","APF","PPO-v1"],M,info["primary_seed"],sha(d/"episodes.json.gz"),False,False,True)
    print("Holdout checked",observed,"actions. Largest step error",worst)
    for s,v in contrasts.items():print(s,{k:x for k,x in v.items() if k not in ("by_layout","excluded")})
    return summary
if __name__=="__main__":
    b=Path(sys.argv[1]).resolve()
    require(b.parent==P/"Runs" and sys.argv[2] in ("--build","--check"),"Choose a study and mode")
    check(b,sys.argv[2])
