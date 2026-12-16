"""Check one independent launcher capture and retain any startup or flight warnings."""
import collections,json,re,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit import BANK,STUDY,inspect,read,sha,require
import orbit
def diagnostics(folder,entry):
    f=folder/entry["case_path"]/"capture/px4.log"
    require(sha(f)==entry["files"]["px4.log"],"Changed console evidence")
    lines=f.read_text("utf8",errors="replace").splitlines()
    at=lambda x:next(i for i,line in enumerate(lines) if x in line)
    ready,armed,disarmed=map(at,["Ready for takeoff!","Armed by external command","Disarmed by landing"])
    require(ready<armed<disarmed,"Unexpected command order")
    warnings=[]
    for i,t in enumerate(lines):
        t=re.sub(r"\x1b\[[0-9;]*m","",t.strip())
        require(not re.search(r"\b(ERROR|FATAL)\b",t),"Review PX4 error in "+str(f))
        if re.search(r"\bWARN\b",t):
            warnings.append({"line":i+1,"phase":"startup" if i<ready else "after start","message":t.split("Preflight Fail: ")[-1]})
    return dict(record=entry["case_path"],ready=ready+1,armed=armed+1,disarmed=disarmed+1,warnings=warnings)
def review(base):
    require(base.parent==STUDY/"Runs" and base.name.startswith("live-"),"Expected a fresh single flight")
    item=read(base/"checked-flight.json")
    case=(base/item["case_path"]).resolve()
    require(case.is_relative_to(base) and case.parent.name=="single","Expected an isolated capture")
    record=inspect(case,base)
    require(item==record,"Changed flight")
    require((base/"Flight-3D.html").is_file(),"Missing replay")
    orbit.single(base,record,BANK[record["layout"]])
    return diagnostics(base,record)
if __name__=="__main__":
    base=Path(sys.argv[1]).resolve()
    print(json.dumps(review(base),indent=2))
