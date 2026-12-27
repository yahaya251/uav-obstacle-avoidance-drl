"""Frozen policies under synthetic sector loss. Standalone Torch diagnostics."""

import argparse
import csv
import hashlib
import io
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from mechanisms import layout_banks, actors, DT, HORIZON, sha

# Same fixed random ranking per layout and tick for both methods.
# No noise is injected into the simulator, goal, feedback velocity or labels.
EXPOSURES = ("original", "loss1", "loss3", "loss6", "stuck3", "false1", "false3")
RNG_SEED = 38205


def inject(obs, rank, mode):
    """Drop up to k received sectors or falsely set k missing flags, retaining the near alarm."""
    exposed = obs.clone()
    if mode == "original":
        return exposed
    flags = exposed[:, 40:]
    ranges = exposed[:, :36]
    # Keep all alarms, even for a failed sensor block. A stale or empty frame
    # is an invalid input handled upstream, outside this partial-loss test.
    if mode.startswith("false"):
        candidate = flags == 0
    else:
        candidate = (flags == 1) & (ranges > 0.)
    if mode == "stuck3":
        centre = rank.argmin(dim=1, keepdim=True)
        indices = (centre + centre.new_tensor([-1, 0, 1])) % 36
    else:
        indices = rank.masked_fill(~candidate, 2.).topk(int(mode[-1]), largest=False).indices
    change = candidate & candidate.new_zeros(candidate.shape).scatter_(1, indices, True)
    flags[change] = float(mode.startswith("false"))
    ranges[change] = 1.
    return exposed


def trials(group, models, device):
    import torch
    from escape_policy import EscapePolicy
    from uav_isaac.geometry import CONFIG, PlanarGeometry, limit_velocity_batch

    geo = PlanarGeometry(group, device=device)
    scenarios = torch.rand((HORIZON, len(group), 36), generator=torch.Generator().manual_seed(RNG_SEED)).to(device)
    for method in ("PPO-frozen", "PPO"):
        actor = EscapePolicy(models[method], device)
        actor.reset(len(group))
        for condition in EXPOSURES:
            pos = geo.start.clone()
            vel = torch.zeros_like(pos)
            active = torch.ones(len(pos), dtype=torch.bool, device=device)
            steps = torch.zeros_like(active, dtype=torch.int32)
            affected, held, code = steps.clone(), steps.clone(), steps.clone()
            low = geo.clearance(pos)
            for i in range(HORIZON):
                normal, _ = geo.observe(pos, vel)
                obs = inject(normal, scenarios[0 if condition == "stuck3" else i], condition)
                minimum = obs[:, :36].amin(dim=1) * CONFIG.sensor_range
                action = actor.act(obs)
                vel, stop = limit_velocity_batch(action, vel, minimum, DT, obs, geo.sector_directions)
                nxt = pos + DT*vel*active[:, None]
                steps += active
                affected += (obs[:,40:] != normal[:,40:]).sum(dim=1).int()*active
                held += active & stop
                low = torch.minimum(low, geo.clearance(nxt))
                hit = geo.collision(pos, nxt)
                goal = (geo.goal-nxt).norm(dim=1) <= CONFIG.goal_radius
                code += torch.where(active, torch.where(hit, 2, goal.int()), 0)
                active &= ~hit & ~goal
                pos = nxt
                if not active.any():
                    break
            counts = torch.bincount(code, minlength=3).tolist()
            print(method, condition, "success/timeout/collision", counts[1], counts[0], counts[2], flush=True)
            for layout, summary in zip(group, torch.stack([steps, affected, held, code, low], dim=1).tolist(), strict=True):
                n, edits, stops, outcome, gap = summary
                yield dict(layout=layout["id"], layout_seed=layout["layout_seed"], method=method,
                           condition=condition, steps=int(n), changed_flags=int(edits), hold_steps=int(stops),
                           outcome=("timeout","success","collision")[int(outcome)], min_clearance_m=round(gap, 5))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=HERE/"Fixtures")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--fresh", action="store_true", help="Use the post-selection 94000 / 95000 holdout")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Use a new output directory")
    from uav_isaac import use_qingyun
    pm = use_qingyun()
    import torch
    torch.set_num_threads(1)
    models = actors(args.study.resolve())
    groups = layout_banks()
    bank = groups["new_standard"] + groups["new_varied"]
    if args.fresh:
        from escape_protocol import stress_layout, layouts
        from uav_nav.benchmark.experiment import FAMILIES, make_layout
        banks = list(groups.values()) + [layouts(k) for k in ("train", "augmented", "validation", "variation")]
        bank = ([make_layout(94000+i, FAMILIES[i % len(FAMILIES)]) for i in range(100)]
                + [stress_layout(95000+i) for i in range(100)])
        entire = [v for rows in banks for v in rows] + bank
        if (len({v["layout_seed"] for v in entire}) != len(entire)
            or len({json.dumps([v[k] for k in ("start", "goal", "obstacles")]) for v in entire}) != len(entire)):
            raise ValueError("The independent panel overlaps an earlier split")
    rows = list(trials(bank, models, args.device))
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=tuple(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    raw = buf.getvalue().encode("ascii")
    meta = dict(schema="partial-loss/1", scope="Torch geometry diagnostics only",
                rows=len(rows), sha256=hashlib.sha256(raw).hexdigest(), rng_seed=RNG_SEED,
                platform_sha256=pm.SPEC_HASH, script=sha(Path(__file__)), device=args.device,
                layout_banks=([94000, 95000] if args.fresh else [92000, 93000]),
                conditions=EXPOSURES, actors={k:sha(p) for k,p in models.items() if p})
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/"loss.csv").write_bytes(raw)
    (args.output/"loss.json").write_text(json.dumps(meta, indent=2)+"\n", encoding="ascii", newline="\n")


if __name__ == "__main__":
    main()
