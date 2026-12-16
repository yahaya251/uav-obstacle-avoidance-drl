"""Allow a complete capture with an audited physical impact to be published as a failure."""
import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit import read,require,inspect,impact_candidate,STUDY
base,batch=[Path(x).resolve() for x in sys.argv[1:]]
require(base.parent==STUDY/"Runs" and batch.is_relative_to(base),"Wrong capture path")
impacts=[]
for job in read(batch/"jobs.json"):
    d=(batch/job).resolve()
    require(d.parent==batch and (d/"status.json").is_file(),"No complete capture for "+job)
    status=read(d/"status.json")
    if status["accepted"]:continue
    require(impact_candidate(d),"Unverified infrastructure error in "+job)
    r=inspect(d,base)
    require(r["outcome"]=="collision" and not r["integration_pass"],"Impact review inconclusive")
    impacts.append(job)
require(impacts,"The batch stopped unexpectedly")
print("Navigation failures retained. Landing checks failed for",", ".join(impacts))
