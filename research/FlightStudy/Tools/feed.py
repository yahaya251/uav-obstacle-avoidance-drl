"""Read the active simulation's plain CSV telemetry. Run by SSH with no ROS client."""
import csv,io,json,math,time
from pathlib import Path
jobs=json.loads(Path("jobs.json").read_bytes())
def emit(obj):print(json.dumps(obj,separators=(",",":"),allow_nan=False),flush=True)
case=None
fp=None
origin=None
last_frame=None
cols=None
start=time.monotonic()
while time.monotonic()-start<14400:
    cases=[x for x in jobs if Path("records",x,"capture","trace.csv").is_file()]
    if cases:
        name=cases[-1]
        d=Path("records",name,"capture")
        if case!=name:
            if fp:fp.close()
            case=name
            fp=(d/"trace.csv").open()
            origin=cols=None
            emit({"case":name,"index":jobs.index(name)+1,"n":len(jobs)})
        chunk=[]
        while True:
            where=fp.tell()
            line=fp.readline()
            if not line.endswith("\n"):
                fp.seek(where)
                break
            if cols is None:
                cols=line.strip().split(",")
                continue
            rec=dict(zip(cols,line.strip().split(",")))
            if not origin:origin=rec
            f=lambda k:float(rec[k])
            chunk.append([round(f("sim_s"),3),rec["phase"],round(f("gz_x"),4),round(f("gz_y"),4),
                round(f("gz_z")-float(origin["gz_z"]),4),round(f("voltage"),3),
                round(f("remaining"),4),int(f("decision")),round(f("nav_s"),3),int(f("armed")),
                int(f("nav_state")),round(f("east")-float(origin["east"]),4),round(f("north")-float(origin["north"]),4),
                round(f("battery_age"),3),round(math.hypot(f("vx"),f("vy")),4),round(f("ff_e"),4),round(f("ff_n"),4)])
        if chunk:emit({"samples":chunk})
    if Path("return.tar.gz").is_file():break
    time.sleep(.65)
if fp:fp.close()
emit({"finished":True})
