"""Make a local all-scenes viewer from a fully checked run. No commands or network."""
from pathlib import Path
import json,sys,hashlib,copy,csv
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/"Tools"))
import audit, effect
def encode(d):return json.dumps(d,separators=(",",":"),allow_nan=False).replace("<","\\u003c")
def make(study_dir,transfer=False):
    base=study_dir/"Transfer" if transfer else study_dir
    study=audit.read(base/"study.json")
    audit.require(study==audit.build(study_dir,audit.read(base/"observations.json"),transfer),"Unverified report")
    if not transfer:
        effect.report(base)
        from all_lab import build
        build(base,False)
    export_views(base,study,study_dir.name,transfer or (study_dir/"Transfer/study.json").is_file())

def export_views(base,study,name,linked):
    gz={"profile":study["profile"],"verified":True,"layouts":study["layouts"],"flights":[]}
    for r in study["flights"]:
        if r["method"] in ("APF","PPO"):
            gz["flights"].append({**{k:r[k] for k in ("layout","method","nav_s","outcome","integration_pass","disarm_s")},
                              "trace":[v[:4]+[v[-1]] for v in r["trace"]]})
        r.pop("files")
    study["name"]=name
    study["linked"]=linked
    study["digest"]=audit.sha(base/"study.json")
    study["rejected"]=audit.read(base/"rejected.json")
    study["probes"]=audit.read(base/"probes.json")
    study["planes"]={k:audit.exit_plane(v) for k,v in audit.BANK.items()}
    template=(root/"Display/compare.html.in").read_text(encoding="utf-8")
    (base/"pairs.json").write_text(encode(gz),encoding="ascii")
    (base/"Compare.html").write_text(template.replace("@STUDY@",encode(study)),encoding="utf-8")
    with (base/"metrics.csv").open("w",newline="",encoding="utf-8") as fp:
        keys=["layout","method","outcome","exit_s","nav_s","post_exit_s","goal_m","path_m","min_clearance_m","contacts","integration_pass","disarm_s","landing_offset_m","contact_nav_s","decision_count","projected","max_projection","guard_steps","power_count","max_gap_s","case_path"]
        w=csv.DictWriter(fp,fieldnames=keys,extrasaction="ignore")
        w.writeheader()
        w.writerows(study["flights"])
    print("All six scenes available in",base/"Compare.html")
if __name__=="__main__":
    location=Path(sys.argv[1]).resolve()
    additional="--transfer" in sys.argv
    make(location,additional)
    if additional:make(location,False)
