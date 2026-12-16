"""Paired Isaac Lab tests of trained and baseline controllers. Never trains or tunes."""
import argparse
import gzip
import sys
import json
from pathlib import Path
from datetime import datetime, timezone
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "src")]
from escape_protocol import SEEDS, HORIZON, layouts, check_splits, counts, sha, exit_plane, exited
from run import direct_action, observations_valid, write_json

TEST_SETS = ("reference","fresh","stress")


def rollout(env, bank, action, name):
    import torch
    obs,_=env.reset(seed=7)
    valid=observations_valid(obs["policy"],len(bank))
    first=[None]*len(bank)
    frames=[env.position.clone()]
    for step in range(1,HORIZON+1):
        with torch.no_grad():
            command=action(obs["policy"])
            obs,reward,terminated,truncated,extras=env.step(command)
            valid &= observations_valid(obs["policy"],len(bank)) & torch.isfinite(reward).all()
        # This adapter retains the executed world pose in final_obs only in training.
        # Capture the pre-reset pose in the evaluation hook instead.
        frames.append(env.trace_pose)
        done=(terminated|truncated).cpu().tolist()
        rows=[i for i,end in enumerate(done) if end and first[i] is None]
        if rows:
            values={k:t[rows].detach().cpu().tolist() for k,t in extras["episode_outcome"].items()}
            for j,i in enumerate(rows):
                first[i]={key:x[j] for key,x in values.items()}
                if first[i]["steps"]!=step:
                    raise RuntimeError("Unexpected auto-reset")
        if all(first):
            break
    if not valid or not all(first):
        raise RuntimeError("Invalid observation or incomplete evaluation")
    positions=torch.stack(frames,dim=1).cpu().tolist()
    records=[]
    for layout, path, result in zip(bank,positions,first,strict=True):
        path=path[:result["steps"]+1]
        plane=exit_plane(layout)
        when=next((j for j,xy in enumerate(path) if exited(plane,xy)),None) if plane else None
        records.append(dict(controller=name,layout_id=layout["id"],family=layout["family"],
                            layout_seed=layout["layout_seed"],exit_step=when,**result,path=path))
    return records


def evaluate(args):
    from isaaclab.app import launch_simulation
    import torch
    from escape_policy import EscapePolicy
    from escape_train import simulator
    torch.set_num_threads(1)
    output=args.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    banks={key:layouts(key) for key in ("train","validation","augmented","variation",*TEST_SETS)}
    check_splits(banks)
    bank=[r for split in TEST_SETS for r in banks[split]]
    sources={f.name:sha(f) for f in [Path(__file__),Path(__file__).with_name("escape_protocol.py"),
             Path(__file__).with_name("escape_train.py"),Path(__file__).with_name("escape_policy.py"),
             Path(__file__).parent/"uav_isaac/env.py",Path(__file__).parent/"uav_isaac/geometry.py",
             Path(__file__).parent/"uav_isaac/env_cfg.py",Path(__file__).parents[1]/"src/uav_nav/benchmark/experiment.py"]}
    checkpoints={"PPO-original":args.original,"PPO-cold-7":args.training/"control7/ppo.zip"}
    for seed in SEEDS:
        path=args.training/f"seed{seed}"
        checkpoints[f"BC-{seed}"]=path/"bc.zip"
        checkpoints[f"PPO-{seed}"]=path/"ppo.zip"
    for folder in {p.parent for name,p in checkpoints.items() if name!="PPO-original"}:
        meta=json.loads((folder/"training.json").read_text())
        if meta["status"]!="completed" or meta["source"]!=sources["escape_train.py"] or meta["protocol"]!=sources["escape_protocol.py"]:
            raise ValueError("Training source mismatch")
        for fname,digest in meta["files"].items():
            if sha(folder/fname)!=digest:
                raise ValueError("Changed training input or checkpoint")
    manifest=dict(started=datetime.now(timezone.utc).isoformat(),sources=sources,device=args.device,
                  gpu=torch.cuda.get_device_name(args.device),checkpoint_sha256={k:sha(p) for k,p in checkpoints.items()},
                  original_run=args.original.resolve().parents[2].name,status="running",scope="Isaac Lab fixed-altitude kinematics")
    write_json(output/"manifest.json",manifest)
    write_json(output/"layouts.json",{key:banks[key] for key in TEST_SETS})
    with simulator(bank,7,args.device) as env:
        original=env._pre_physics_step
        def record_pose(actions):
            original(actions)
            env.trace_pose=env.position.clone()
        env._pre_physics_step=record_pose
        summaries={}
        episodes=[]
        with gzip.open(output/"paths.jsonl.gz","wt",encoding="ascii",compresslevel=4) as f:
            for method in ("APF","Direct",*checkpoints):
                if method=="APF":
                    act=env.geometry.apf_action
                elif method=="Direct":
                    act=direct_action
                else:
                    ctrl=EscapePolicy(checkpoints[method],args.device)
                    ctrl.reset(len(bank))
                    act=ctrl.act
                records=rollout(env,bank,act,method)
                summaries[method]={}
                for i,split in enumerate(TEST_SETS):
                    group=records[i*60:(i+1)*60]
                    summaries[method][split]=counts(group)
                    for row in group:
                        row["split"]=split
                        f.write(json.dumps({"method":method,"id":row["layout_id"],"xy":row.pop("path")},separators=(",",":"),allow_nan=False)+"\n")
                    episodes.extend(group)
                print(method,[(k,v["success"],v["u_exit"],v["u_success"]) for k,v in summaries[method].items()],flush=True)
        write_json(output/"episodes.json",episodes)
        write_json(output/"summary.json",summaries)
        manifest.update(status="completed",finished=datetime.now(timezone.utc).isoformat(),
                        outputs={n:sha(output/n) for n in ("episodes.json","summary.json","layouts.json","paths.jsonl.gz")})
        write_json(output/"manifest.json",manifest)
        print("Paired evaluation completed",len(episodes),flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    for key in ("training","output","original"):
        parser.add_argument("--"+key,type=Path,required=True)
    parser.add_argument("--device",default="cuda:0")
    evaluate(parser.parse_args())
