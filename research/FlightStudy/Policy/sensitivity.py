"""Secondary analysis after model selection. No changes to the primary ranking."""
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

def evaluate(base):
    from isaaclab.app import launch_simulation
    import torch
    from uav_nav.benchmark.experiment import make_layout,FAMILIES
    from escape_policy import EscapePolicy
    torch.set_num_threads(1)
    winner=json.loads((base/"winner.json").read_bytes())
    if validate(base)!=winner["scores"] or winner["scores"][0]["seed"]!=winner["seed"]:raise RuntimeError("Selection mismatch")
    main=base/"isaac"
    out=base/"sensitivity"
    out.mkdir()
    banks=json.loads((main/"layouts.json").read_bytes())
    manifest=json.loads((main/"manifest.json").read_bytes())
    if manifest["model"]!=winner["model_sha256"] or sha(main/"layouts.json")!=manifest["files"]["layouts.json"]:
        raise RuntimeError("Main experiment must be verified first")
    bank=[r for v in banks.values() for r in v]
    split={r["id"]:s for s,rows in banks.items() for r in rows}
    info=dict(start=datetime.now(timezone.utc).isoformat(),mode="Post-selection descriptive sensitivity only",
      device=torch.cuda.get_device_name(0),code=sha(Path(__file__)),dt=DT,horizon=HORIZON,models={},
      bank_sha256=sha(main/"layouts.json"),selected=winner["seed"],split_counts={})
    runs=[]
    with simulator(bank,7,"cuda:0") as env:
        step=env._pre_physics_step
        def capture(actions):
            step(actions)
            env.trace_pose=env.position.clone()
        env._pre_physics_step=capture
        # Reuse the main actor's records. Every additional policy is a distinct checkpoint.
        for seed,kind in [(x,k) for x in (7,17,27) for k in ("bc","ppo")
                          if k=="bc" or x!=winner["seed"]]:
            folder=base/("seed%d"%seed)
            ckpt=folder/(kind+".zip")
            teacher=json.loads((folder/"training.json").read_bytes())
            if teacher["files"][ckpt.name]!=sha(ckpt):raise RuntimeError("Checkpoint integrity")
            method=kind.upper()+"-"+str(seed)
            info["models"][method]=sha(ckpt)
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
            files={name:sha(out/name) for name in ("episodes.json.gz",)})
        (out/"manifest.json").write_text(json.dumps(info,indent=2))
if __name__=="__main__":evaluate(Path(sys.argv[1]).resolve())
