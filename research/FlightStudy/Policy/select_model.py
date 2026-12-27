"""Select by held-out validation only, then export the frozen inference actor."""
from pathlib import Path
from hashlib import sha256
import sys,json,math,zipfile,io
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
LAB=ROOT/"isaac_lab"
def sha(p):return sha256(p.read_bytes()).hexdigest()
def check_platform(folder, m):
    root=HERE.parents[1]/"Platform"
    sources={"source":HERE/"train.py","platform_sha256":root/"qingyun2.json",
             "sensor_sha256":root/"mid360_torch.py","sensor_model_sha256":root/"platform_model.py",
             **{name+"_sha256":LAB/"uav_isaac"/(name+".py") for name in ("env","env_cfg","geometry")}}
    if m.get("platform")!="Qingyun-2" or any(m.get(k)!=sha(p) for k,p in sources.items()):
        raise ValueError("Different airframe, sensor or training implementation")
    example=json.loads((folder/"examples.json").read_bytes())
    blocked=sorted(k for k,v in example.items() if v==0)
    train=json.loads((folder/"train-layouts.json").read_bytes())
    rollout=json.loads((folder/"rollout-layouts.json").read_bytes())
    if (len(example)!=300 or set(example)!={r["id"] for r in train} or sum(example.values())!=m["examples"]
            or blocked or m["blocked_starts"] or m["input_width"]!=76 or min(example.values())<=0
            or len(rollout)!=64 or len({r["id"] for r in rollout})!=64 or any(r not in train for r in rollout)):
        raise ValueError("Changed supervision population")
    rows=json.loads((folder/"validation-layouts.json").read_bytes())
    if len(rows)!=60 or len({row["id"] for row in rows})!=60:
        raise ValueError("Validation set size")
    for key,group in zip(("episodes_ppo","variation_ppo"),(rows[:20],rows[20:])):
        summary=m[key]
        outcomes=summary["episodes"]
        arrivals=[r for r in group if outcomes[r["id"]]["outcome"]=="success"]
        if (set(outcomes)!={r["id"] for r in group} or len(arrivals)!=summary["success"] or
                sum(r["family"] in ("u_trap","u_stress") for r in arrivals)!=summary["u_success"]):
            raise ValueError("Validation counts")

def validate(base,qingyun=False):
    scores=[]
    for seed in (7,17,27):
        folder=base/f"seed{seed}"
        f=folder/"training.json"
        m=json.loads(f.read_bytes())
        if not (m["status"]=="completed" and m["seed"]==seed and m["rl_steps"]==303104 and
                m["teacher_routes"]==300 and not m["control"] and
                m["examples"]==(49461 if qingyun else 49451) and
                m.get("base_trainer_sha256",m["source"])==sha(LAB/"escape_train.py") and
                m["protocol"]==sha(LAB/"escape_protocol.py")):
            raise ValueError(f"Training receipt mismatch in {folder}")
        if qingyun:check_platform(folder,m)
        for k,digest in m["files"].items():
            if sha(folder/k)!=digest:raise ValueError("Training evidence changed")
        sets=(m["episodes_ppo"],m["variation_ppo"])
        scores.append(dict(seed=seed,standard=sets[0]["success"],varied=sets[1]["success"],
                     successes=sum(z["success"] for z in sets),u_arrivals=sum(z["u_success"] for z in sets),
                     steps=sum(e["steps"] for z in sets for e in z["episodes"].values()),
                     digest=sha(f),elapsed_s=m["elapsed_seconds"],ppo_s=m["rl_seconds"]))
    return sorted(scores,key=lambda s:(-s["successes"],-s["u_arrivals"],s["steps"],s["seed"]))

def select(base,qingyun=False):
    import torch
    import numpy as np
    scores=validate(base,qingyun)
    seed=scores[0]["seed"]
    src=base/f"seed{seed}"/"ppo.zip"
    with zipfile.ZipFile(src) as z:
        state=torch.load(io.BytesIO(z.read("policy.pth")),map_location="cpu",weights_only=True)
    layers=[]
    width=76 if qingyun else 40
    obs=torch.rand((256,width),generator=torch.Generator().manual_seed(3260))
    obs[:,36:40]=2.*obs[:,36:40]-1.
    if qingyun:
        obs[:,40:]=(obs[:,40:]>.25).float()
        obs[:,:36].masked_fill_(obs[:,40:]==0.,1.)
    y=obs.clone()
    for name,activation in (("mlp_extractor.policy_net.0","tanh"),("mlp_extractor.policy_net.2","tanh"),("action_net","clip")):
        w,b=state[name+".weight"],state[name+".bias"]
        layers.append(dict(weight=w.tolist(),bias=b.tolist(),activation=activation))
        y=torch.nn.functional.linear(y,w,b)
        y=y.tanh() if activation=="tanh" else y.clamp(-1.,1.)
    data=dict(seed=seed,source_sha256=sha(src),layers=layers)
    if qingyun:data.update(input_width=76)
    out=base/"actor_v2.json"
    out.write_text(json.dumps(data,separators=(",",":"),allow_nan=False),encoding="ascii")
    meta=dict(seed=seed,model_sha256=sha(src),actor_sha256=sha(out),scores=scores,
              trainer_adapter_sha256=sha(HERE/"train.py"),protocol_sha256=sha(HERE.parent/"Protocol.json"),
              selection="Validation only. Max arrivals, max U arrivals, min steps, min seed")
    if qingyun:meta.update(input_width=76,platform_sha256=sha(HERE.parents[1]/"Platform/qingyun2.json"))
    w=base/"winner.json"
    w.write_text(json.dumps(meta,indent=2),encoding="ascii")
    sys.path[:0]=[str(HERE.parent/"Sim"),str(HERE.parents[1]/"CrossSim/Policy")]
    import controller
    controller.HERE=base
    controller.actor.cache_clear()
    replay=np.array([controller.action("PPO",row) for row in obs.tolist()])
    meta["export_max_absolute_error"]=float(np.abs(y.numpy()-replay).max())
    if meta["export_max_absolute_error"]>1e-5:raise ValueError("Actor export accuracy")
    w.write_text(json.dumps(meta,indent=2,allow_nan=False)+"\n",encoding="ascii")
    print(json.dumps(meta,indent=2))

if __name__=="__main__":select(Path(sys.argv[1]).resolve(),"--qingyun" in sys.argv)
