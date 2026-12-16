"""Verify newly collected flights on the local project VM. Keep all outputs separate."""
import csv,sys,os,json,shutil
from pathlib import Path
here=Path(__file__).resolve().parents[1]
home=Path("/home/uav/uav-nav-runtime")
if here.parent!=home/"fst" or not here.name.startswith("gui-") or b"linux,dummy-virt" not in Path("/sys/firmware/devicetree/base/compatible").read_bytes():
    raise RuntimeError("Use the managed simulator")
sys.path.insert(0,str(here/"Tools"))
import audit,publish
from audit import require,read,ORDER,sha
audit.CROSS=here/"CrossSim"
from reference import select_transfer
def local_transfer():
    return select_transfer(home/"flight-runs",here,Path.home()/"uav_project/src/PX4-Autopilot/build/px4_sitl_default/bin/px4")
def put(folder,name,value):
    (folder/name).write_text(json.dumps(value,separators=(",",":"),allow_nan=False),encoding="utf8")
def main():
    if sys.argv[1:]==["--find-transfer"]:
        print("Matched filter reference:",local_transfer())
        return
    out=Path.cwd().resolve()
    require(out.is_relative_to(home/"flight-runs") and out.name in ("registered","transfer","guidance"),"Expected new capture folder")
    records=out/"records"
    require((out/"return.tar.gz").is_file(),"Incomplete capture")
    archive=records/"input.tar.gz"
    if not archive.exists():os.link(out/"input.tar.gz",archive)
    require(sha(archive)==sha(out/"input.tar.gz"),"Changed input archive")
    jobs=read(out/"jobs.json")
    plan=[k+"+"+m for k in ORDER for m in ("APF","PPO")]+[k+"+PPO-v1" for k in ORDER[-2:]]
    if out.name=="guidance":
        sys.path.insert(0,str(here/"Guidance"))
        import prepare,review
        plan=[k+"+APF-VG" for k in ORDER]
        for name,content in prepare.inputs().items():require((out/name).read_bytes()==content,"Unexpected guest code")
        put(records,"variant.json",prepare.plan())
    require(jobs==plan or len(jobs)==1 and jobs[0] in plan,"Unexpected case plan")
    reference=read(here/"study.json")
    require(reference["verified"] and reference["winner"]==read(out/"winner.json") and
            sha(out/"actor_v2.json")==reference["winner"]["actor_sha256"],"Actor differs from the installed study")
    require(reference["layouts"]==[audit.BANK[k] for k in ORDER] and len(reference["isaac"])==18,"Layout mismatch")
    flights=[]
    for name in jobs:
        folder=records/name
        require((folder/"status.json").is_file(),"Incomplete capture "+name)
        f=audit.inspect(folder,out)
        require(f["profile"]==out.name,"Unexpected command filter")
        require(f["observer"] and f["pace"] and f["rtf_cap"]==.40 and
                "WIA paced physics active" in (folder/"capture/gazebo.log").read_text(errors="replace"),"Timing evidence")
        print(f["layout"],f["method"],f["outcome"],"navigation %.3f s"%f["nav_s"],"recovery",
              "PASS" if f["integration_pass"] else "FAILED","battery PASS","matched references",f["px4_moving_refs"],flush=True)
        flights.append(f)
    if len(flights)==1:
        import orbit
        orbit.single(out,flights[0],audit.BANK[flights[0]["layout"]])
        print("Single flight verified at",out/"checked-flight.json")
        return
    require(all(x["stack"]==flights[0]["stack"] and x["firmware"]==flights[0]["firmware"] for x in flights),"Mixed simulator versions")
    incidents=[x["case_path"] for x in flights if not x["integration_pass"]]
    base=out.parent/"Review"
    if out.name=="guidance":
        dest=base/"Guidance"
        dest.mkdir(parents=True,exist_ok=True)
        ref=base/"Transfer/study.json"
        if not ref.is_file():
            source=local_transfer()
            other=base/"Transfer"
            other.mkdir(exist_ok=True)
            for fn in ("study.json","rejected.json","probes.json"):
                shutil.copyfile(source.parent/fn,other/fn)
            shutil.copyfile(here/"Isaac-All.html",other/"Isaac-All.html")
            require(sha(ref)==sha(source),"Filter reference changed")
            publish.export_views(other,read(ref),"Ubuntu "+source.parents[2].name,False)
        review.output(dest,review.build(flights,ref),ref)
        print("Verified APF-VG results",dest,"linked to",ref)
        return
    transfer=out.name=="transfer"
    dest=base/"Transfer" if transfer else base
    dest.mkdir(parents=True,exist_ok=True)
    result=dict(verified=True,profile=out.name,integration_pass=len(flights)-len(incidents),incidents=incidents,
                layouts=reference["layouts"],isaac=reference["isaac"],winner=reference["winner"],flights=flights,
                isaac_reference_sha256=sha(here/"study.json"),guest_capture=str(out),frames=reference["frames"])
    if transfer and (base/"study.json").is_file():
        first=read(base/"study.json")
        require(first["winner"]==result["winner"] and first["layouts"]==result["layouts"],"Mismatched main record")
        ref=first["flights"][0]
        require(all(x["firmware"]==ref["firmware"] and all(v==ref["stack"][k] for k,v in x["stack"].items() if k!="feedback.py")
                    for x in flights),"Unmatched simulation")
    put(dest,"rejected.json",incidents)
    put(dest,"probes.json",[])
    put(dest,"study.json",result)
    if not transfer or not (base/"study.json").exists():
        shutil.copyfile(here/"Isaac-All.html",dest/"Isaac-All.html")
    linked=(base/"study.json").is_file() and (base/"Transfer/study.json").is_file()
    publish.export_views(dest,result,"Ubuntu "+out.parent.name,linked)
    if linked:publish.export_views(base,read(base/"study.json"),"Ubuntu "+out.parent.name,True)
    print("Verified flight records",dest,". Isaac Lab reference from installed study.",flush=True)
if __name__=="__main__":main()
