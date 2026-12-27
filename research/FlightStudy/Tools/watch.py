"""Local read-only telemetry viewer. The data channel cannot publish vehicle commands."""
from pathlib import Path
import os,time,sys,subprocess as sp,json,re
SOURCE=Path(__file__).resolve().parent
root=SOURCE.parents[1]
batch=Path(sys.argv[1]).resolve()
if not batch.is_relative_to(SOURCE.parent/"Runs"):raise ValueError("Unexpected output path")
session=(batch/"guest-id.txt").read_text().strip()
if not re.fullmatch("uav-nav-runtime/fst/[a-f0-9-]+",session):raise ValueError("Wrong guest ID")
state={"started":int(time.time()*1000),"samples":[],"finished":False}
if (batch/"layouts.json").exists():
    sys.path.insert(0,str(root/"Platform"))
    from regression_geometry import bank as registered_rooms
    bank=registered_rooms()
    if bank!=json.loads((batch/"layouts.json").read_bytes()):raise ValueError("Unexpected regression geometry")
else:
    bank=json.loads((root/"CrossSim/Policy/layouts.json").read_bytes())
dest=batch/"live.html"
def save():
    state["stamp"]=int(time.time()*1000)
    tmp=batch/"feed.tmp"
    tmp.write_text("window.receive("+json.dumps(state,separators=(",",":"),allow_nan=False).replace("<","\\u003c")+")",encoding="ascii")
    for i in range(8):
        try:tmp.replace(batch/"feed.js");return
        except PermissionError:time.sleep(.05)
save()
sys.path.insert(0,str(SOURCE))
import orbit
import tarfile
vehicle=None
with tarfile.open(batch/"input.tar.gz") as bundle:
    if "qingyun2.json" in bundle.getnames():
        vehicle=json.load(bundle.extractfile("qingyun2.json"))
orbit.live(batch,bank,vehicle)
page=(SOURCE.parent/"Display/live.html.in").read_text(encoding="utf-8").replace("@BANK@",json.dumps(bank))
if vehicle:page=page.replace("X500 flight monitor","Qingyun-2 flight monitor")
dest.write_text(page,encoding="utf-8")
if "--open" in sys.argv:
    os.startfile(dest)
    os.startfile(batch/"Live-3D.html")
print("Telemetry mirror",dest,flush=True)
with (SOURCE/"feed.py").open("rb") as read:
    p=sp.Popen(["ssh.exe","-F",str(batch/"guest.conf"),"wia3002-ubuntu",
       "cd "+session+" && python3 -B -u -"],stdin=read,stdout=sp.PIPE,text=True)
for line in p.stdout:
    packet=json.loads(line)
    if "case" in packet:
        state["samples"]=[]
        state.update(packet)
        print("Observing",state["case"],flush=True)
    elif "samples" in packet:
        state["samples"].extend(packet["samples"])
        if len(state["samples"])>16000:raise ValueError("Unexpected frame count")
    elif packet.get("finished"):state["finished"]=True
    save()
if p.wait()!=0:raise RuntimeError("Viewer disconnected. The independent test is unaffected.")
print("Guest recording finished. The window shows the last sample.")
