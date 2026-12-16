"""Recreate six APF-VG missions and explicitly link the measured speed-limited controls."""
from pathlib import Path
import json,sys,io,csv,tarfile,hashlib
HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parent/"Tools")]
import audit,prepare
from audit import require,read,sha,ORDER
def dump(value):
    return json.dumps(value,ensure_ascii=True,allow_nan=False,separators=(",",":")).replace("<","\\u003c")
keys="layout method outcome exit_s nav_s post_exit_s goal_m path_m min_clearance_m contacts integration_pass disarm_s landing_offset_m decision_count redirects projected guard_steps px4_moving_refs power_count max_gap_s max_battery_age_s case_path".split()
def pack(f):
    base={k:f[k] for k in keys if k in f}
    base["trace"]=[v[:4]+[v[-1]] for v in f["trace"]]
    return base
def build(flights,ref_path):
    ref=read(ref_path)
    require(ref["verified"] and ref["profile"]=="transfer" and len(ref["flights"])==14,"Use a verified speed-limited reference")
    require(ref["layouts"]==[audit.BANK[k] for k in ORDER],"Unexpected layouts")
    require(len(flights)==6 and {f["layout"] for f in flights}==set(ORDER),"Expected six different APF-VG flights")
    ordered=sorted(flights,key=lambda f:ORDER.index(f["layout"]))
    baseline=ref["flights"][0]
    for f in ordered:
        require(f["method"]=="APF-VG" and f["profile"]=="guidance","Unexpected method")
        require(f["pace"] and f["observer"] and f["rtf_cap"]==.40 and f["stack"]==ordered[0]["stack"],"Scheduling changed")
        require(f["firmware"]==baseline["firmware"] and all(v==baseline["stack"][k] for k,v in f["stack"].items()
                 if k not in ("harness.py","feedback.py")),"Different simulator")
    return dict(profile="guidance",verified=True,reference_sha256=sha(ref_path),plan=prepare.plan(),
                layouts=ref["layouts"],flights=ordered,reused=12,frames=ref["frames"])
def output(dest,data,ref_path,verify=False):
    require(sha(ref_path)==data["reference_sha256"],"Reference changed")
    ref=read(ref_path)
    reuse=[pack(f) for f in ref["flights"] if f["method"] in ("PPO","APF")]
    require(len(reuse)==12 and {(f["layout"],f["method"]) for f in reuse}=={(k,m) for k in ORDER for m in ("PPO","APF")},"Incorrect reference")
    vg=[pack(f) for f in data["flights"]]
    pairs=dict(verified=True,profile="guidance",layouts=data["layouts"],flights=vg+[f for f in reuse if f["method"]=="PPO"])
    buf=io.StringIO(newline="")
    writer=csv.DictWriter(buf,fieldnames=keys,extrasaction="ignore")
    writer.writeheader()
    writer.writerows(vg)
    display=dict(pairs,flights=vg+reuse,source=data["reference_sha256"])
    html=(HERE/"compare.html.in").read_text(encoding="utf8").replace("@PAYLOAD@",dump(display))
    items={"study.json":dump(data),"metrics.csv":buf.getvalue(),"pairs.json":dump(pairs),"Compare.html":html}
    for k,s in items.items():
        p=dest/k
        if verify or (k=="study.json" and p.exists()):require(p.read_bytes()==s.encode(),"Changed guidance file "+k)
        else:p.write_bytes(s.encode())
    if not verify:output(dest,data,ref_path,True)
def inspect_local(base):
    root=base/"Guidance"
    profiles={k+"+APF-VG" for k in ORDER}
    unique={}
    for folder in sorted(root.glob("*/jobs.json")):
        plan=read(folder)
        require(len(plan)==len(set(plan)) and set(plan)<=profiles,"Job list changed")
        batch=folder.parent
        if not (batch/"input.tar.gz").exists():continue
        with tarfile.open(batch/"input.tar.gz") as ar:
            require(json.loads(ar.extractfile("jobs.json").read())==plan,"Unexpected job order")
            for name,original in prepare.inputs().items():
                require(ar.extractfile(name).read()==original,"Changed guest script "+name)
        for key in plan:
            path=batch/key
            if not (path/"status.json").is_file():continue
            if not read(path/"status.json")["accepted"] and not audit.impact_candidate(path):
                print("Infrastructure issue, see",path,file=sys.stderr)
                continue
            require(key not in unique,"Duplicate flight "+key)
            unique[key]=audit.inspect(path,base)
    return unique
if __name__=="__main__":
    b=Path(sys.argv[1]).resolve()
    require(b.parent==HERE.parent/"Runs","Expected an existing study")
    unique=inspect_local(b)
    if sys.argv[2]=="--missing":
        print(",".join(k+"+APF-VG" for k in ORDER if k+"+APF-VG" not in unique))
        sys.exit(0)
    require(sys.argv[2] in ("--build","--check"),"Choose --build or --check")
    ref=b/"Transfer/study.json"
    data=build(list(unique.values()),ref)
    output(b/"Guidance",data,ref,sys.argv[2]=="--check")
    for r in data["flights"]:
        print(r["layout"],r["outcome"],r["nav_s"],"s",r["redirects"],"redirects",r["contacts"],"contacts",
              "battery gap",r["max_gap_s"],"s","recovered",r["integration_pass"])
    print("APF-VG verified. Six measured flights, twelve linked records.")
