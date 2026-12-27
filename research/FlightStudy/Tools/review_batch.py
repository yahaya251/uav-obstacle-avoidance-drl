"""Retain measured failures. Distinguish an aborted start from a navigation trial."""
import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit import read,require,inspect,impact_candidate,STUDY

def aborted_start(folder):
    c=folder/"capture"
    if not all((c/name).is_file() for name in ("result.json","events.jsonl","decisions.jsonl")):
        return False
    result=read(c/"result.json")
    events=[json.loads(line)["event"] for line in (c/"events.jsonl").read_bytes().splitlines()]
    return (result["outcome"]=="invalid" and result["violations"]==["battery status"] and
            result["landed"] and result["disarmed"] and result["decisions"]==0 and
            (c/"decisions.jsonl").stat().st_size==0 and "invalid_power" in events and
            "navigation" not in events and "terminal" not in events and events[-1]=="landed_disarmed")

def failed_attach(folder):
    c=folder/"capture"
    if (c/"events.jsonl").exists() or (c/"result.json").exists():
        return False
    if not all((c/n).is_file() for n in ("px4.log","trace.csv","decisions.jsonl","session.json")):
        return False
    px4=(c/"px4.log").read_text(errors="replace")
    trace=(c/"trace.csv").read_bytes().splitlines()
    return ("gz_bridge failed to start and attach to existing model" in px4
            and "Armed by external command" not in px4 and "Takeoff detected" not in px4
            and (c/"decisions.jsonl").stat().st_size==0 and len(trace)==1
            and trace[0].startswith(b"wall_s,sim_s,phase,") and read(c/"session.json")["type"]=="simulation-only")

def review(base,batch,allow_retry):
    require(base.parent==STUDY/"Runs" and batch.is_relative_to(base),"Wrong capture path")
    impacts=[]
    starts={}
    for job in read(batch/"jobs.json"):
        d=(batch/job).resolve()
        require(d.parent==batch and (d/"status.json").is_file(),"No complete capture for "+job)
        status=read(d/"status.json")
        if status["accepted"]:continue
        if allow_retry and status["name"]==job:
            reason=None
            if status["simulation"]==status["power"]==0 and aborted_start(d):
                reason="telemetry"
            elif status["simulation"] and status["power"] and failed_attach(d):
                reason="model attachment"
            if reason:
                require(reason not in starts,"Repeated startup errors. Inspect the guest before resuming.")
                starts[reason]=job
                continue
        require(impact_candidate(d),"Unverified infrastructure error in "+job)
        r=inspect(d,base,regression=(batch/"layouts.json").exists())
        require(r["outcome"]=="collision" and not r["integration_pass"],"Impact review inconclusive")
        impacts.append(job)
    require(impacts or starts,"The batch stopped unexpectedly")
    if impacts:print("Navigation failures retained. Recovery incomplete for",", ".join(impacts))
    if starts:print("AbortedStart="+",".join(starts.values()))

if __name__=="__main__":
    review(Path(sys.argv[1]).resolve(),Path(sys.argv[2]).resolve(),"--allow-startup-retry" in sys.argv[3:])
