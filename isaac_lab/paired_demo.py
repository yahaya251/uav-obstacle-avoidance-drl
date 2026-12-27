#!/usr/bin/env python3
"""Compare live APF and a frozen deterministic PPO in paired Isaac Lab arenas."""
import argparse
from contextlib import ExitStack
from hashlib import sha256
import os
from pathlib import Path
import re
import sys
from time import perf_counter, sleep

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "src")]
from paired_core import (Cycle, PAIRS, Recorder, SIDES, check_left_right, now,
                         ordered_layouts, save_json)
from run import observations_valid


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", required=True, type=Path, help="Exported policy JSON or a local SB3 PPO archive.")
    parser.add_argument("--output", required=True, type=Path, help="New or empty results directory.")
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--cycles", type=int, help="Pairs to complete. Default GUI loops. Headless defaults to 1.")
    args = parser.parse_args(argv)
    if args.cycles is None:
        args.cycles = 1 if args.headless else 0
    if args.cycles < 0 or (args.headless and args.cycles == 0):
        parser.error("Use a positive number of pairs, or 0 for an unbounded GUI loop.")
    if not re.fullmatch(r"cuda:(0|[1-9]\d*)", args.device):
        parser.error("Choose an available CUDA device, e.g. cuda:0.")
    if not args.checkpoint.is_file():
        parser.error("Missing checkpoint.")
    if args.output.exists() and (not args.output.is_dir() or any(args.output.iterdir())):
        parser.error("Use a new or empty output directory.")
    return args


def launch(stack, cfg, args):
    from isaaclab.app import launch_simulation

    saved = sys.argv
    try:
        sys.argv = saved[:1]
        if os.getenv("UAV_ISAAC_PORTABLE_ROOT"):
            portable = Path(os.environ["UAV_ISAAC_PORTABLE_ROOT"]).resolve()
            portable.mkdir(parents=True, exist_ok=True)
            sys.argv.extend(("--portable", "--portable-root", str(portable)))
        stack.enter_context(launch_simulation(cfg, {
            "device": args.device, "visualizer": "none" if args.headless else "kit", "livestream": 0,
        }))
    finally:
        sys.argv = saved


def environment(cfg):
    from uav_isaac.env import UAVEnv
    import torch

    class SynchronizedEnv(UAVEnv):
        """Defer only terminal resets. The inherited stepping and scoring rules stay intact."""
        def _reset_envs_from_buffer(self):
            # DirectRLEnv normally resets a finished slot immediately. Instead hold the
            # displayed terminal pose and use a single explicit reset for the next pair.
            return self.reset_buf.new_empty((0,), dtype=torch.int32)

    return SynchronizedEnv(cfg=cfg)


def choose_actions(obs, slots, cycle, apf, policy):
    """Infer from each active row only. Finished and off-camera slots receive zero."""
    import torch
    left, right = slots
    actions = obs.new_zeros((obs.shape[0], 2))
    if "APF" not in cycle.final:
        actions[left:left+1] = apf(obs[left:left+1])
    if "PPO" not in cycle.final:
        actions[right:right+1] = policy.act(obs[right:right+1])
    if not bool(torch.isfinite(actions).all()):
        raise RuntimeError("Invalid action.")
    return actions


def wait_until(env, timeline, deadline, hud=None):
    if timeline is None:
        return True
    while env.sim.is_running():
        playing = timeline.is_playing()
        if hud is not None:
            hud.playback(playing)
        if playing and perf_counter() >= deadline:
            return True
        env.sim.render()
        sleep(1 / 90)
    return False


def display(env, policy, args, manifest, active_pairs=PAIRS):
    import torch
    check_left_right(env.scene.env_origins.detach().cpu().tolist(), active_pairs)
    timeline = hud = None
    if not args.headless:
        if not env.sim.has_gui:
            raise RuntimeError("Expected a Kit viewport.")
        import omni.timeline
        from paired_hud import PairedHUD
        timeline = omni.timeline.get_timeline_interface()
        hud = PairedHUD(env, policy.label if policy.width == 40 else "PPO (76D)", active_pairs)
    recorder = Recorder(args.output)
    completed = 0
    while not args.cycles or completed < args.cycles:
        if timeline and not env.sim.is_running():
            return completed
        slots = active_pairs[completed % len(active_pairs)]
        indices = list(slots)
        layout = env.cfg.layouts[slots[0]]
        if layout != env.cfg.layouts[slots[1]]:
            raise RuntimeError("The layout pair is not identical.")
        cycle = Cycle(completed + 1, layout, env.step_dt, env.max_episode_length)
        policy.reset(1)
        obs, _ = env.reset()
        if not bool((env.velocity[indices] == 0).all()) or not torch.equal(
            obs["policy"][slots[0]], obs["policy"][slots[1]]
        ):
            raise RuntimeError("The reset states differ.")
        recorder.reset(cycle, slots, env.position[indices].cpu().tolist())
        if hud is not None:
            hud.select(slots, cycle)
            env.sim.render()
        if not completed:
            manifest["status"] = "running"
            save_json(args.output / "manifest.json", manifest)
            print("Looping live APF and PPO." if hud else "Checking paired headless cycles.", flush=True)
        print(f"Reset pair {cycle.number} on {layout['id']}.", flush=True)
        deadline = perf_counter() + 0.8
        while not cycle.complete:
            if not wait_until(env, timeline, deadline, hud):
                recorder.emit(cycle, "closed")
                return completed
            deadline = perf_counter() + env.step_dt
            if not bool(observations_valid(obs["policy"], env.num_envs)):
                raise RuntimeError("Invalid navigation observation.")
            actions = choose_actions(obs["policy"], slots, cycle, env.geometry.apf_action, policy)
            obs, rewards, terminated, truncated, extras = env.step(actions)
            if not bool(torch.isfinite(rewards[indices]).all()):
                raise RuntimeError("Non-finite active reward.")
            ends = (terminated | truncated)[indices].cpu().tolist()
            values = {key: value[indices].cpu().tolist() for key, value in extras["episode_outcome"].items()}
            rows = [{key: value[i] for key, value in values.items()} for i in range(2)]
            messages = cycle.accept(env.position[indices].cpu().tolist(), rows, ends)
            for event in messages:
                recorder.emit(cycle, **event)
                if event["event"] == "terminal":
                    # This is after the first terminal step has been recorded. Only
                    # the presentation hold gets zero velocity, never an active trial.
                    env.velocity[slots[SIDES.index(event["controller"])]].zero_()
            if hud is not None:
                hud.update(cycle)
            if cycle.step % 5 == 0 or messages or cycle.complete:
                save_json(args.output / "latest.json", cycle.snapshot())
        recorder.finish(cycle)
        completed += 1
        manifest["completed_cycles"] = completed
        save_json(args.output / "manifest.json", manifest)
        print(f"Completed pair {completed} on {layout['id']}. " +
              " | ".join(f"{s} {cycle.final[s]['outcome']} ({cycle.final[s]['steps']} steps)" for s in SIDES),
              flush=True)
        if not wait_until(env, timeline, perf_counter() + 1.8, hud):
            break
    return completed


def main(argv=None, *, layout_builder=ordered_layouts, active_pairs=PAIRS, extra=None):
    args = parse_args(argv)
    from isaaclab.app import launch_simulation  # Kit bootstrap precedes torch on Windows.
    import torch
    from uav_isaac.env_cfg import UAVEnvCfg, CONTROL_PERIOD_S, EPISODE_STEPS
    from uav_nav.benchmark.experiment import make_layout
    from escape_policy import EscapePolicy

    torch.set_num_threads(1)
    if not torch.cuda.is_available() or int(args.device.split(":")[1]) >= torch.cuda.device_count():
        raise RuntimeError(f"Unavailable CUDA device {args.device}.")
    args.output.mkdir(parents=True, exist_ok=True)
    cfg = UAVEnvCfg()
    cfg.layouts = layout_builder(make_layout)
    cfg.scene.num_envs = len(cfg.layouts)
    cfg.scene.env_spacing = 13.2
    cfg.sim.device = args.device
    cfg.seed = 7
    cfg.compute_final_obs = False
    cfg.track_episode_outcomes = True
    save_json(args.output / "layouts.json", cfg.layouts)
    manifest = {
        "scope": "Live fixed-altitude kinematic simulation. Demonstration seeds only.",
        "started_at": now(), "status": "starting", "headless": args.headless, "device": args.device,
        "checkpoint_sha256": sha256(args.checkpoint.read_bytes()).hexdigest(), "seed": cfg.seed,
        "left": "APF", "right": EscapePolicy.label, "period_s": CONTROL_PERIOD_S,
        "horizon": EPISODE_STEPS, "slots": active_pairs, "requested_cycles": args.cycles, "completed_cycles": 0,
        "source_sha256": {fn: sha256((HERE / fn).read_bytes()).hexdigest() for fn in (
            "paired_demo.py", "paired_hud.py", "paired_core.py", "escape_policy.py",
            "uav_isaac/env.py", "uav_isaac/env_cfg.py", "uav_isaac/geometry.py",
        )},
    }
    if extra:
        if extra.keys() & manifest.keys():
            raise ValueError("Custom display metadata shadows core fields")
        manifest.update(extra)
    save_json(args.output / "manifest.json", manifest)
    try:
        policy = EscapePolicy(args.checkpoint, args.device)
        with ExitStack() as stack:
            launch(stack, cfg, args)
            env = environment(cfg)
            stack.callback(env.close)
            with torch.no_grad():
                count = display(env, policy, args, manifest, active_pairs)
            if args.headless and count != args.cycles:
                raise RuntimeError("Incomplete headless comparison.")
            manifest.update(status="completed" if count == args.cycles and args.cycles else "closed",
                            finished_at=now())
            save_json(args.output / "manifest.json", manifest)
    except (Exception, KeyboardInterrupt, SystemExit) as exc:
        manifest.update(status="interrupted" if isinstance(exc, KeyboardInterrupt) else "failed",
                        finished_at=now(), error=repr(exc))
        save_json(args.output / "manifest.json", manifest)
        raise


if __name__ == "__main__":
    main()
