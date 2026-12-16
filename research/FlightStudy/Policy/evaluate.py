"""Single, headless Isaac Lab comparison. Separate monitored layouts and untouched sets."""
from pathlib import Path
import json,sys,gzip
from datetime import datetime,timezone
HERE=Path(__file__).resolve().parent
REPO=HERE.parents[2]
LAB=REPO/"isaac_lab"
sys.path[:0]=[str(HERE),str(LAB),str(REPO/"src")]
from escape_protocol import DT,HORIZON,sha,counts,stress_layout,layouts
from escape_eval import rollout
from escape_train import simulator
from select_model import validate
from escape_actor import CROSS, LAYOUT_SHA256, REFERENCE_MODEL, checked_json, reference_actor

def evaluate(base):
    from isaaclab.app import launch_simulation
    import torch
    from uav_nav.benchmark.experiment import make_layout,FAMILIES
    from escape_policy import EscapePolicy
    torch.set_num_threads(1)
    winner=json.loads((base/"winner.json").read_bytes())
    if validate(base)!=winner["scores"] or winner["scores"][0]["seed"]!=winner["seed"]:raise RuntimeError("Selection mismatch")
    model=base/("seed%d/ppo.zip"%winner["seed"])
    previous=reference_actor()
    if sha(model)!=winner["model_sha256"]:
        raise ValueError("Checkpoint changed")
    out=base/"isaac"
    out.mkdir()
    banks=dict(paired=list(checked_json(CROSS/"layouts.json", LAYOUT_SHA256).values()),
      standard=[make_layout(90000+i,FAMILIES[i%5]) for i in range(60)],
      varied=[stress_layout(91000+i) for i in range(40)])
    shapes=set()
    ids=set()
    for bank in [layouts(split) for split in ["train","augmented","validation","variation"]]+list(banks.values()):
        for row in bank:
            sig=json.dumps([row[key] for key in ("start","goal","obstacles")])
            if sig in shapes or row["layout_seed"] in ids: raise ValueError("Data leakage")
            shapes.add(sig)
            ids.add(row["layout_seed"])
    bank=[r for v in banks.values() for r in v]
    split={r["id"]:s for s,rows in banks.items() for r in rows}
    (out/"layouts.json").write_text(json.dumps(banks,indent=1))
    info=dict(start=datetime.now(timezone.utc).isoformat(),mode="Isaac Lab fixed-height kinematics",
      device=torch.cuda.get_device_name(0),code=sha(Path(__file__)),dt=DT,horizon=HORIZON,model=sha(model),old=sha(previous),
      old_model_sha256=REFERENCE_MODEL,inference=sha(LAB/"escape_policy.py"),split_counts={})
    runs=[]
    with simulator(bank,7,"cuda:0") as env:
        step=env._pre_physics_step
        def capture(actions):
            step(actions)
            env.trace_pose=env.position.clone()
        env._pre_physics_step=capture
        for method,ckpt in (("APF",None),("PPO-v1",previous),("PPO",model)):
            if ckpt is None:
                act=env.geometry.apf_action
            else:
                policy=EscapePolicy(ckpt,"cuda:0")
                policy.reset(len(bank))
                act=policy.act
            current=rollout(env,bank,act,method)
            for r in current:
                r["split"]=split[r["layout_id"]]
                if len(r["path"])!=r["steps"]+1:raise RuntimeError("Wrong trajectory")
            info["split_counts"][method]={k:counts([r for r in current if r["split"]==k]) for k in banks}
            print(method,info["split_counts"][method],flush=True)
            runs+=current
        with gzip.open(out/"episodes.json.gz","wt",encoding="ascii") as file:
            json.dump(runs,file,allow_nan=False,separators=(",",":"))
        info.update(status="completed",end=datetime.now(timezone.utc).isoformat(),
            files={name:sha(out/name) for name in ("episodes.json.gz","layouts.json")})
        (out/"manifest.json").write_text(json.dumps(info,indent=2))
if __name__=="__main__":evaluate(Path(sys.argv[1]).resolve())
