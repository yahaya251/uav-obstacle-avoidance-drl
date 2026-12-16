"""A post-selection holdout with a common velocity projection in Isaac Lab only."""
from pathlib import Path
import hashlib,gzip,sys,json,math,types
from datetime import datetime,timezone
HERE=Path(__file__).resolve().parent
P=HERE.parent
REPO=P.parents[1]
LAB=REPO/"isaac_lab"
sys.path[:0]=[str(HERE),str(P/"Policy"),str(P/"Guidance"),str(P/"Sim"),str(P.parent/"CrossSim/Policy"),str(LAB),str(REPO/"src")]
from escape_protocol import DT,HORIZON,SPLITS,layouts,stress_layout,counts,sha
from escape_actor import REFERENCE_MODEL, reference_actor
import approach,detour
METHODS=["APF","APF-VG","PPO-v1","PPO"]

def read(p):return json.loads(p.read_bytes())
def require(v,description):
    if not v:raise ValueError(description)
def sources():
    files=[HERE/"Plan.json",HERE/"sample.py",P/"Guidance/detour.py",P/"Sim/approach.py",LAB/"escape_eval.py",LAB/"escape_protocol.py",
       LAB/"escape_policy.py",LAB/"escape_actor.py",LAB/"escape_train.py",LAB/"uav_isaac/env.py",LAB/"uav_isaac/geometry.py",REPO/"src/uav_nav/benchmark/experiment.py"]
    return {f.name:sha(f) for f in files}
def sample(base):
    from uav_nav.benchmark.experiment import make_layout,FAMILIES
    win=read(base/"winner.json")
    actor=base/("seed%d/ppo.zip"%win["seed"])
    require(sha(actor)==win["model_sha256"],"Model mismatch")
    previous=[l for v in SPLITS for l in layouts(v)]
    previous.extend(l for ls in read(base/"isaac/layouts.json").values() for l in ls)
    key=lambda r:json.dumps([r[v] for v in ("start","goal","obstacles")],separators=(",",":"))
    seeds={r["layout_seed"] for r in previous}
    shapes={key(r) for r in previous}
    size=len(seeds)
    groups={"standard":[make_layout(92000+i,FAMILIES[i%5]) for i in range(100)],
            "varied":[stress_layout(93000+i) for i in range(80)]}
    for r in sum(groups.values(),[]):
        require(r["layout_seed"] not in seeds and key(r) not in shapes,"Holdout leakage")
        seeds.add(r["layout_seed"])
        shapes.add(key(r))
    info=dict(prior_unique_seeds=size,new_seeds=180,shared=0,guard_constants=[approach.BUFFER,approach.HORIZON],
              primary_seed=win["seed"],models={"PPO":sha(actor),"PPO-v1":sha(reference_actor())},
              old_model_sha256=REFERENCE_MODEL,sources=sources(),dt=DT,horizon=HORIZON,
              method_order=METHODS,scope="New layouts, shared projected velocity in Isaac Lab kinematics only")
    return groups,info
def freeze(base):
    d=base/"Replication"
    groups,info=sample(base)
    content=json.dumps(groups,separators=(",",":"),allow_nan=False).encode()
    info["layouts_sha256"]=hashlib.sha256(content).hexdigest()
    if (d/"lock.json").is_file():
        require(read(d/"lock.json")==info and (d/"layouts.json").read_bytes()==content,"Holdout inputs have changed")
    else:
        d.mkdir(exist_ok=True)
        with (d/"layouts.json").open("xb") as f:f.write(content)
        with (d/"lock.json").open("x") as f:json.dump(info,f,indent=2)
    print("Holdout locked.",info["prior_unique_seeds"],"previous unique seeds, 180 new, 0 shared.",info["layouts_sha256"][:18],flush=True)
    return groups,info
def execute(base):
    groups,info=freeze(base)
    d=base/"Replication"
    if any((d/s).exists() for s in ("manifest.json","episodes.json.gz")): raise RuntimeError("Capture exists. Use verify.py")
    bank=sum(groups.values(),[])
    split={r["id"]:name for name,g in groups.items() for r in g}
    from escape_train import simulator
    from escape_eval import rollout
    import torch
    from escape_policy import EscapePolicy
    torch.set_num_threads(1)
    now=lambda:datetime.now(timezone.utc).isoformat()
    manifest=dict(start=now(),source=sha(d/"lock.json"),status="running",counts={})
    from isaaclab.app import launch_simulation
    recorded=[]
    with simulator(bank,7,"cuda:0") as env:
        # Bind the existing environment step to a local adapter without editing the
        # simulator class, baseline, original velocity limiter or any other process.
        original=env._pre_physics_step.__func__
        require(original.__code__.co_names.count("limit_velocity_batch")==1,"Unexpected Isaac step")
        nominal=original.__globals__["limit_velocity_batch"]
        def limited(actions,velocity,ranges,dt):
            v,guard=nominal(actions,velocity,ranges,dt)
            obs=env._policy_obs.detach().cpu().tolist()
            require(len(obs)==len(bank) and len(obs[0])==40,"Invalid sensor rows")
            output=[]
            for item,requested in zip(obs,v.detach().cpu().tolist(),strict=True):
                bounds=approach.boundaries(item)
                pair=approach.project(requested,bounds)
                require(all(a*pair[0]+b*pair[1]<=c+1e-6 for a,b,c in bounds),"Velocity constraint failed")
                output.append(pair)
            replacement=v.new_tensor(output)
            audit.append(torch.cat([v,replacement],dim=1).clone())
            return replacement,guard
        adapted=types.FunctionType(original.__code__,{**original.__globals__,"limit_velocity_batch":limited},original.__name__,
                                      original.__defaults__,original.__closure__)
        def capture(action):
            adapted(env,action)
            env.trace_pose=env.position.clone()
        env._pre_physics_step=capture
        def redirect(o):
            altered=[]
            for v in o.detach().cpu().tolist():altered.append(detour.local_goal(v))
            return env.geometry.apf_action(o.new_tensor(altered))
        for name in METHODS:
            audit=[]
            if name=="APF":fn=env.geometry.apf_action
            elif name=="APF-VG":fn=redirect
            else:
                model=reference_actor() if name=="PPO-v1" else base/("seed%d/ppo.zip"%info["primary_seed"])
                policy=EscapePolicy(model,"cuda:0")
                policy.reset(len(bank))
                fn=policy.act
            rows=rollout(env,bank,fn,name)
            velocities=torch.stack(audit,dim=1).detach().cpu().tolist()
            for r,commands in zip(rows,velocities,strict=True):
                r["split"]=split[r["layout_id"]]
                r["velocity"]=commands[:r["steps"]]
                require(len(r["path"])==r["steps"]+1==len(r["velocity"])+1,"Incomplete episode")
            recorded.extend(rows)
            manifest["counts"][name]={s:counts([r for r in rows if r["split"]==s]) for s in groups}
            print(name,manifest["counts"][name],flush=True)
        with gzip.open(d/"episodes.json.gz","xt",encoding="ascii") as file:
            json.dump(recorded,file,separators=(",",":"),allow_nan=False)
        manifest.update(end=now(),episodes=sha(d/"episodes.json.gz"),status="complete")
        (d/"manifest.json").write_text(json.dumps(manifest,indent=2))
if __name__=="__main__":
    base=Path(sys.argv[1]).resolve()
    require(base.parent==P/"Runs","Use a project study")
    if sys.argv[2]=="--freeze":freeze(base)
    elif sys.argv[2]=="--evaluate":execute(base)
    else:raise SystemExit("Use --freeze or --evaluate")
