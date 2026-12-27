"""Post-selection component study for Qingyun-2. Never changes the release actor."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import sys
import zipfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from evaluate import STUDY, LAB, actors, sources
sys.path.insert(0, str(STUDY/"Policy"))
from escape_protocol import SEEDS, RL_STEPS, layouts, sha
from select_model import validate
from train import demonstrations
from escape_train import simulator, pretrain, corrupt_sectors

KIND = ("bc", "anchors", "ppo", "combined", "clamped")
LAYERS = ("mlp_extractor.policy_net.0", "mlp_extractor.policy_net.2", "action_net")


def require(valid, why):
    if not valid:
        raise ValueError(why)


def actor(state):
    return {"input_width": 76, "layers": [
        dict(weight=state[k+".weight"].tolist(), bias=state[k+".bias"].tolist(), activation=f)
        for k,f in zip(LAYERS, ("tanh","tanh","clip"), strict=True)
    ]}


def load_weights(path):
    import torch
    with zipfile.ZipFile(path) as stream:
        return torch.load(io.BytesIO(stream.read("policy.pth")), map_location="cpu", weights_only=True)


def save(path, data):
    with path.open("x", encoding="ascii", newline="\n") as stream:
        json.dump(data, stream, allow_nan=False, separators=(",",":"))
        stream.write("\n")


def study(base, target, seed, device):
    from uav_isaac import use_qingyun
    pm = use_qingyun()
    from isaaclab.app import launch_simulation
    from isaaclab_rl.sb3 import Sb3VecEnvWrapper
    from stable_baselines3 import PPO
    import torch
    torch.set_num_threads(1)

    source = base/f"seed{seed}"
    receipt = json.loads((source/"training.json").read_bytes())
    selected = json.loads((base/"winner.json").read_bytes())
    require(validate(base, True) == selected["scores"], "Expected the complete original training study")
    chosen = json.loads(actors(base)["PPO"].read_bytes())
    initial_state = load_weights(source/"bc.zip")
    final_state = load_weights(source/"ppo.zip")
    if seed == selected["seed"]:
        require(actor(final_state)["layers"] == chosen["layers"], "Deployed actor mismatch")
    folder = target/f"seed{seed}"
    folder.mkdir(parents=True, exist_ok=False)
    report = dict(seed=seed, device=device, script=sha(Path(__file__)), code=sources(),
                  source=sha(source/"training.json"), platform=pm.SPEC_HASH,
                  checkpoint={k: receipt["files"][k] for k in ("bc.zip","ppo.zip")},
                  rollout=receipt["files"]["rollout-layouts.json"], selection=False,
                  combined_steps=receipt["rl_steps"], combined_anchors=len(receipt["anchors"])*16)
    bank = layouts("train")
    regular = [r for r in bank if r["family"] != "u_trap"]
    original, weights = demonstrations(bank+layouts("augmented"), device)
    digest = lambda x: hashlib.sha256(x.numpy().tobytes()).hexdigest()
    require(digest(original) == receipt["examples_sha256"] and
            weights == json.loads((source/"examples.json").read_bytes()), "Changed training data")
    rollout = json.loads((source/"rollout-layouts.json").read_bytes())
    # Use the original training trajectories and checkpoint for the combined
    # setting. Only PPO-only and clamped need new simulated experience.
    with simulator(rollout, seed, device, training=True) as env:
        wrapped = Sb3VecEnvWrapper(env)

        def make_learner(learning, supervised, clamped):
            data = original
            rng = torch.Generator().manual_seed(1000+seed)

            class Variant(PPO):
                updates = 0

                def train(self):
                    if learning:
                        super().train()
                    if supervised:
                        for _ in range(16):
                            sample = data[torch.randint(len(data), (512,), generator=rng)]
                            x = corrupt_sectors(sample[:, :-2].clone(), rng)
                            prediction = self.policy.action_net(self.policy.mlp_extractor.forward_actor(x))
                            loss = torch.nn.functional.mse_loss(prediction, sample[:, -2:])
                            optimiser.zero_grad()
                            loss.backward()
                            torch.nn.utils.clip_grad_norm_(params, 1.)
                            optimiser.step()
                            self.updates += 1

            model = Variant("MlpPolicy", wrapped, n_steps=128, batch_size=256, learning_rate=1.5e-5,
                            policy_kwargs={"log_std_init":-1.9,"net_arch":[128,128]},
                            n_epochs=5, device="cpu", seed=seed, verbose=0)
            params = list(model.policy.mlp_extractor.policy_net.parameters())+list(model.policy.action_net.parameters())
            optimiser = torch.optim.Adam(params, lr=.00004)
            init_hash = hashlib.sha256(json.dumps(actor(model.policy.state_dict())).encode()).hexdigest()
            if clamped:
                # Post-corruption clamp. Never mutate the memory seen by the
                # simulator, guard, demonstration generator or label function.
                def hide(module, args):
                    values = args[0].clone()
                    values[:,40:] = 1.
                    return (values,)
                model.policy.mlp_extractor.policy_net.register_forward_pre_hook(hide)
                model.policy.mlp_extractor.value_net.register_forward_pre_hook(hide)
            losses = pretrain(model, data, seed)
            counts = []
            for k,beta in enumerate((.60, .30, .12, 0.)):
                extra,_ = demonstrations(regular, device, model, beta)
                counts.append(len(extra))
                data = torch.cat((original, extra))
                losses.extend(pretrain(model, data, seed+k+1, epochs=14, lr=.00045))
            if not clamped:
                require(receipt["anchor_data_sha256"] == digest(data) and receipt["aggregation"] == counts,
                        "Reconstructed anchor examples differ from original")
                require(actor(model.policy.state_dict()) == actor(initial_state),
                        "BC tensor mismatch. No paired result is admissible.")
                require(losses == receipt["bc_loss"], "Supervised trace mismatch")
            return model, data, dict(initialisation=init_hash, clamped=clamped, anchor_data=digest(data),
                               aggregation=counts, examples=digest(original))

        no_anchor, samples, normal = make_learner(True, False, False)
        report["baseline"] = normal
        save(folder/"bc.json", actor(initial_state))
        save(folder/"combined.json", actor(final_state))
        # Clone just the supervised starting policy for the isolated anchor
        # updates. Restore the PyTorch RNG before sampling PPO actions.
        import copy
        anchor_policy = copy.deepcopy(no_anchor.policy)
        before = torch.random.get_rng_state()
        opt = torch.optim.Adam(list(anchor_policy.mlp_extractor.policy_net.parameters())+
                               list(anchor_policy.action_net.parameters()), lr=.00004)
        generator = torch.Generator().manual_seed(1000+seed)
        for _ in range(37*16):
            part = samples[torch.randint(len(samples), (512,), generator=generator)]
            x = corrupt_sectors(part[:,:-2].clone(), generator)
            pred = anchor_policy.action_net(anchor_policy.mlp_extractor.forward_actor(x))
            loss = torch.nn.functional.mse_loss(pred, part[:,-2:])
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(opt.param_groups[0]["params"], 1.)
            opt.step()
        report["anchor_steps"] = 37*16
        save(folder/"anchors.json", actor(anchor_policy.state_dict()))
        torch.random.set_rng_state(before)
        print("BC tensors, data and losses matched. Starting PPO without anchors.", flush=True)
        no_anchor.learn(total_timesteps=RL_STEPS)
        require(no_anchor.num_timesteps == RL_STEPS and no_anchor.updates == 0, "PPO arm")
        report["ppo_steps"] = no_anchor.num_timesteps
        save(folder/"ppo.json", actor(no_anchor.policy.state_dict()))
        blind, _, info = make_learner(True, True, True)
        require(normal["initialisation"] == info["initialisation"], "Initial actor mismatch")
        report["clamped"] = info
        print("Starting the clamped network comparison.", flush=True)
        blind.learn(total_timesteps=RL_STEPS)
        require(blind.num_timesteps == RL_STEPS and blind.updates == 592, "Clamped arm")
        report.update(clamped_steps=blind.num_timesteps, clamped_anchors=blind.updates)
        save(folder/"clamped.json", actor(blind.policy.state_dict()))
        report["policies"] = {k:sha(folder/f"{k}.json") for k in KIND}
        save(folder/"component.json", report)
        print("Verified five component settings for seed", seed, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--study", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--seed", type=int, choices=SEEDS, required=True)
    p.add_argument("--device", default="cuda:0")
    args = p.parse_args()
    study(args.study.resolve(), args.output.resolve(), args.seed, args.device)
