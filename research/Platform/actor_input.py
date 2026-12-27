"""Post-selection Torch intervention. Freeze the actor and change only its mask inputs.

The limiter always receives the actual perturbed observation. Each controller's
output affects its own later state. This diagnostic adds no new layouts.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from kit_loss import bank, require, load_csv, FIX, actors, EXPOSURES, HORIZON, DT, RNG_SEED, inject, sha
from kit_loss import check as check_reference

FIELDS = ("condition", "layout", "outcome", "steps", "hold_steps", "changed_flags",
          "min_clearance_m", "unseen_inputs")
LABELS = ("timeout", "success", "collision")


def network_view(scan, force):
    if not force:
        return scan
    data = scan.clone()
    data[:, 40:] = 1.
    return data


def simulate(study, device, force):
    from escape_policy import EscapePolicy
    from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch
    import torch
    torch.set_num_threads(1)
    cases = bank()
    geo = PlanarGeometry(cases, device=device)
    ranks = torch.rand((HORIZON, len(cases), 36), generator=torch.Generator().manual_seed(RNG_SEED)).to(device)
    policy = EscapePolicy(actors(study)["PPO"], device)
    policy.reset(len(cases))
    for mode in EXPOSURES:
        pos = geo.start.clone()
        vel = torch.zeros_like(pos)
        live = torch.ones(len(cases), device=device, dtype=torch.bool)
        steps = torch.zeros_like(live, dtype=torch.int32)
        held, edits, code, unseen = (steps.clone() for _ in range(4))
        clearance = geo.clearance(pos)
        for i in range(HORIZON):
            normal, _ = geo.observe(pos, vel)
            obs = inject(normal, ranks[0 if mode == "stuck3" else i], mode)
            state = network_view(obs, force)
            minimum = obs[:, :36].amin(dim=1) * CONFIG.sensor_range
            vel, stop = limit_velocity_batch(policy.act(state), vel, minimum, DT, obs, geo.sector_directions)
            nxt = pos + DT*vel*live[:, None]
            steps += live
            held += stop & live
            edits += (normal[:, 40:] != obs[:, 40:]).sum(dim=1).int() * live
            unseen += (obs[:, 40:] == 0).sum(dim=1).int() * live
            clearance = torch.minimum(clearance, geo.clearance(nxt))
            hit = geo.collision(pos, nxt)
            goal = (geo.goal-nxt).norm(dim=1) <= CONFIG.goal_radius
            code += torch.where(live, torch.where(hit, 2, goal.int()), 0)
            live &= ~hit & ~goal
            pos = nxt
            if not live.any():
                break
        values = torch.stack([code, steps, held, edits, clearance, unseen], dim=1).tolist()
        for row, (outcome, ticks, stops, changes, gap, missing) in zip(cases, values, strict=True):
            yield dict(condition=mode, layout=row["id"], outcome=LABELS[int(outcome)], steps=int(ticks),
                       hold_steps=int(stops), changed_flags=int(changes), min_clearance_m=round(gap, 5),
                       unseen_inputs=int(missing))


def reference(study):
    target = study/"kit-loss" if study != FIX else FIX
    panel = study/"fresh" if study != FIX else FIX
    check_reference(study, panel, target)
    records = [r for r in load_csv(target/"kit_loss.csv") if r["method"] == "PPO"]
    return target, records


def compare(original, forced):
    require(len(original) == len(forced) == 1400, "Expected seven paired conditions")
    expected = [(c, x["id"]) for c in EXPOSURES for x in bank()]
    for source in (original, forced):
        require([(r["condition"], r["layout"]) for r in source] == expected, "Wrong record order")
    for r in forced:
        steps = int(r["steps"])
        mode = r["condition"]
        limit = 0 if mode == "original" else int(mode[-1])
        require(r["outcome"] in LABELS and 1 <= steps <= HORIZON
                and (r["outcome"] != "timeout" or steps == HORIZON)
                and 0 <= int(r["hold_steps"]) <= steps and 0 <= int(r["unseen_inputs"]) <= steps*35
                and 0 <= int(r["changed_flags"]) <= steps*limit
                and math.isfinite(float(r["min_clearance_m"])), "Impossible intervention result")
    result = {}
    for mode in EXPOSURES:
        pairs = [(a, b) for a, b in zip(original, forced, strict=True) if a["condition"] == mode]
        def reached(row):
            return row["outcome"] == "success"
        both = sum(reached(a) and reached(b) for a, b in pairs)
        obs = sum(reached(a) for a, b in pairs)
        fake = sum(reached(b) for a, b in pairs)
        result[mode] = dict(both=both, observed_only=obs-both, all_ones_only=fake-both,
                            neither=len(pairs)-obs-fake+both, observed=obs, all_ones=fake,
                            observed_steps=sum(int(a["steps"]) for a, b in pairs),
                            all_ones_steps=sum(int(b["steps"]) for a, b in pairs),
                            collisions=sum(b["outcome"] == "collision" for a, b in pairs))
    return result

def run(study, check):
    target, original = reference(study)
    csv_path = target/"actor_input.csv"
    meta_path = target/"actor_input.json"
    device = json.loads(((FIX if study == FIX else study/"fresh")/"loss.json").read_bytes())["device"]
    if not check:
        require(study != FIX and not meta_path.exists() and not csv_path.exists(), "Use a new run with a Kit panel")
        from uav_isaac import use_qingyun
        use_qingyun()
        for a, b in zip(original, simulate(study, device, False), strict=True):
            require(all(str(a[k]) == str(b[k]) for k in FIELDS[:6])
                    and abs(float(a["min_clearance_m"])-b["min_clearance_m"]) <= .00002,
                    "Control did not reproduce "+a["layout"]+" "+a["condition"])
        print("Reproduced all 1,400 unchanged policy records before intervention.", flush=True)
        forced = list(simulate(study, device, True))
        compare(original, forced)
        with csv_path.open("x", encoding="ascii", newline="") as stream:
            out = csv.DictWriter(stream, FIELDS, lineterminator="\n")
            out.writeheader()
            out.writerows(forced)
    data = load_csv(csv_path)
    result = compare(original, data)
    record = dict(schema="actor-input/1", scope="post-selection Torch diagnostic", script=sha(Path(__file__)),
                  device=device, setup=sha(target/"kit_loss.json"), actor=sha(actors(study)["PPO"]),
                  sha256=sha(csv_path), rank_seed=RNG_SEED, replayed=len(original), intervention=len(data),
                  comparison=result)
    if not check:
        with meta_path.open("x", encoding="ascii", newline="\n") as stream:
            json.dump(record, stream, indent=2, allow_nan=False)
            stream.write("\n")
    require(json.loads(meta_path.read_bytes()) == record, "Unmatched actor intervention receipt")
    for mode, r in result.items():
        print(mode, "observed", r["observed"], "ones", r["all_ones"], "only",
              r["observed_only"], r["all_ones_only"], "collisions", r["collisions"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=FIX)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    run(args.study.resolve(), args.check)
