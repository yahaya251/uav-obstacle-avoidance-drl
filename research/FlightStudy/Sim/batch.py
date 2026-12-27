"""Run each requested diagnostic exactly once on this local Ubuntu QEMU guest."""
from pathlib import Path
import subprocess as sp
import os,json,sys,shutil,tarfile,time
D=Path(__file__).resolve().parent
if not (D.is_relative_to(Path("/home/uav/uav-nav-runtime")) and b"linux,dummy-virt" in Path("/sys/firmware/devicetree/base/compatible").read_bytes()):
    raise RuntimeError("The managed project guest is required")
os.chdir(D)
os.environ.update(OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",PYTHONDONTWRITEBYTECODE="1")
from frozen import load_layouts
bank=load_layouts()
queue=json.loads((D/"jobs.json").read_bytes())
if len(set(queue))!=len(queue) or not 1<=len(queue)<=18: raise RuntimeError("Invalid job count")
for name in queue:
    layout,method=name.split("+")
    if method not in ("PPO","APF","PPO-v1") or layout not in bank:raise RuntimeError("Unknown simulation case")
flags=sp.check_output(["pkg-config","--cflags","--libs","gz-sim8","gz-plugin2"],text=True).split()
if (D/"qingyun2.json").is_file():
    import build_platform
    build_platform.build(D)
else:
    print("Building the wall-clock pacer for the project guest",flush=True)
    sp.run(["g++","-std=c++17","-shared","-fPIC","-O0","pace.cc","-o","libWiaPace.so",*flags],check=True)
    flags=sp.check_output(["pkg-config","--cflags","--libs","gz-transport13","gz-msgs10"],text=True).split()
    print("Building the read-only native pose and contact observer",flush=True)
    sp.run(["g++","-std=c++17","-shared","-fPIC","-O1","observe.cc","-o","observe.so",*flags],check=True)
results=D/"records"
results.mkdir()
issues=[]
infrastructure=set()
for i,name in enumerate(queue):
    case=results/name
    case.mkdir()
    for p in D.iterdir():
        if p.is_file() and p.suffix in (".py",".json",".sh",".xml",".cc") and p.name not in ("jobs.json","batch.py"):
            shutil.copyfile(p,case/p.name)
    layout,method=name.split("+")
    (case/"case.json").write_text(json.dumps(dict(layout=layout,method=method)))
    print(time.strftime("%H:%M:%S"),i+1,"of",len(queue),name,flush=True)
    with (case/"job.log").open("w") as fp:
        rc=sp.run(["bash","start.sh"],cwd=case,stdout=fp,stderr=sp.STDOUT).returncode
    out=case/"capture"
    ac=sp.run(["python3","-B","read_power.py","."],cwd=case).returncode
    if ac==0:
        ulgs=list((case/"px4-work/log").glob("*/*.ulg"))
        if len(ulgs)==1:shutil.copyfile(ulgs[0],out/ulgs[0].name)
    if rc or ac:
        print("FAIL",name,rc,ac,flush=True)
        for f in [case/"job.log",out/"feedback.log",out/"px4.log"]:
            if f.is_file():print(f.name,f.read_text(errors="replace")[-700:],flush=True)
        issues.append(name)
    else:
        v=json.loads((out/"result.json").read_bytes())
        p=json.loads((out/"power.json").read_bytes())
        print("Recorded",v,"ULog verified",p["passed"],flush=True)
        if v["violations"] or not p["passed"]:issues.append(name)
    (case/"status.json").write_text(json.dumps(dict(name=name,simulation=rc,power=ac,accepted=name not in issues)))
    if name in issues:
        events=out/"events.jsonl"
        last=json.loads(events.read_bytes().splitlines()[-1]) if events.is_file() and events.stat().st_size else {}
        # Retain failed recoveries for host review. Two physical contacts do
        # not mean the ROS bridge or simulator is broken.
        if ac or last.get("event")!="recovery_stopped":
            infrastructure.add(name)
    if len(infrastructure)>=2 and all(k in infrastructure for k in queue[i-1:i+1]):
        print("Repeated infrastructure error. Remaining jobs deferred.",flush=True)
        break
with tarfile.open("return.tar.gz","w:gz",compresslevel=3) as bundle:
    for case in results.iterdir():
        for item in ("capture","case.json","job.log","status.json"):
            path=case/item
            if path.exists():bundle.add(path,arcname=case.name+"/"+item)
if issues:
    print("Check before scoring",issues,flush=True)
    raise SystemExit(2)
