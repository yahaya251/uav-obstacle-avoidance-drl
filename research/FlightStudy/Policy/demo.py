"""Paired Isaac Lab exhibition using a portable policy or a new local export."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
LAB = HERE.parents[2] / "isaac_lab"
sys.path[:0] = [str(LAB), str(LAB.parent / "src")]
from escape_actor import CROSS, LAYOUT_SHA256, checked_json, selected_actor
import paired_core as pairs


ORDER = ("open-50000", "single_obstacle-50001", "corridor-50003",
         "staggered-50012", "u_trap-50004", "u_trap-50009")
BANK = checked_json(CROSS / "layouts.json", LAYOUT_SHA256)
SCHEDULE = tuple((BANK[key]["layout_seed"], BANK[key]["family"]) for key in ORDER)
SLOTS = pairs.PAIRS[:len(ORDER)]


def include_regressions():
    """Add the three pre-identified failures only to the Qingyun display."""
    from escape_protocol import stress_layout
    global ORDER, BANK, SCHEDULE, SLOTS
    extra = [stress_layout(i) for i in (91000, 91005, 91020)]
    BANK = {**BANK, **{r["id"]:json.loads(json.dumps(r)) for r in extra}}
    ORDER = ORDER[:6] + tuple(r["id"] for r in extra)
    SCHEDULE = tuple((BANK[key]["layout_seed"], BANK[key]["family"]) for key in ORDER)
    # Square 6x6 grid, using nine adjacent pairs. Spare rows stay still and hidden.
    SLOTS = tuple((base+6+i, base+i) for base in (0,12,24) for i in range(3))


def setup(factory):
    if len(SLOTS) == 9:
        rows = [BANK[ORDER[0]]] * 36
        for name, slots in zip(ORDER, SLOTS, strict=True):
            for i in slots:
                rows[i] = BANK[name]
        layouts = tuple(rows)
    else:
        layouts = pairs.ordered_layouts(factory, SCHEDULE + SCHEDULE[:2])
    for name, slots in zip(ORDER, SLOTS, strict=True):
        for slot in slots:
            if json.loads(json.dumps(layouts[slot])) != BANK[name]:
                raise ValueError("Mismatched geometry")
    return layouts


def provenance(winner):
    return dict(actor_training_seed=winner["seed"], model_sha256=winner["model_sha256"],
                active_layouts=list(ORDER), adapter_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                actor_reader_sha256=sha256((LAB / "escape_actor.py").read_bytes()).hexdigest())


def audit(out, file, winner, minimum):
    import paired_check

    meta = json.loads((out / "manifest.json").read_bytes())
    if (any(meta.get(key) != value for key, value in provenance(winner).items())
            or meta["slots"] != [list(pair) for pair in SLOTS]
            or meta["checkpoint_sha256"] != winner["actor_sha256"]):
        raise ValueError("Display identity mismatch")
    layouts = json.loads((out / "layouts.json").read_bytes())
    if any(layouts[i] != BANK[k] for k, slots in zip(ORDER, SLOTS) for i in slots):
        raise ValueError("Layout mismatch")
    checked = paired_check.audit(out, file, minimum, active_pairs=SLOTS, schedule=SCHEDULE)
    return dict(passed=checked["passed"], mode="headless" if meta["headless"] else "live GUI",
                actor_training_seed=winner["seed"], environment_seed=meta["seed"],
                status=checked["status_at_read"], pairs=checked["verified_pairs"],
                verified_resets=checked["verified_resets"], movements=checked["verified_motion_events"],
                first_rotation=checked["first_rotation"], model=winner["model_sha256"],
                actor_sha256=checked["checkpoint_sha256"],
                scope="Display only. No additional research trials.")


def main():
    options = argparse.ArgumentParser(description=__doc__)
    options.add_argument("--study", type=Path, default=HERE.parent / "Fixtures",
                         help="Directory with actor_v2.json and winner.json. Defaults to the shipped pair.")
    mode = options.add_mutually_exclusive_group(required=True)
    mode.add_argument("--audit", type=Path, help="Check an existing session without launching Kit.")
    mode.add_argument("--output", type=Path, help="New or empty directory for a live session.")
    options.add_argument("--minimum", type=int, default=6, help="Complete pairs required during audit.")
    options.add_argument("--headless", action="store_true", help="Skip the GUI. Runs one full rotation by default.")
    options.add_argument("--cycles", type=int, help="Number of pairs. The GUI loops by default.")
    options.add_argument("--device", default="cuda:0")
    options.add_argument("--qingyun", action="store_true", help="Use the Qingyun-2 and Mid-360 profile")
    args = options.parse_args()
    if args.qingyun:
        from uav_isaac import use_qingyun
        platform = use_qingyun()
        include_regressions()
    winner, checkpoint = selected_actor(args.study.resolve())
    if args.qingyun and winner.get("input_width") != platform.OBS_WIDTH:
        raise ValueError("Expected the current coverage-aware checkpoint")
    if args.audit:
        capture = json.loads((args.audit / "manifest.json").read_bytes())
        if capture.get("platform_sha256") != (platform.SPEC_HASH if args.qingyun else None):
            raise ValueError("Incorrect display profile")
        if args.qingyun and capture.get("sensor_sha256") != sha256((platform.ROOT / "mid360_torch.py").read_bytes()).hexdigest():
            raise ValueError("Changed sensor")
        print(json.dumps(audit(args.audit, checkpoint, winner, max(args.minimum, len(SLOTS))), indent=2))
    else:
        import paired_demo
        launch = ["--output", str(args.output), "--device", args.device, "--checkpoint", str(checkpoint)]
        if args.headless:
            launch.append("--headless")
        if args.cycles is not None or args.headless:
            launch.extend(["--cycles", str(args.cycles if args.cycles is not None else len(SLOTS))])
        extra = provenance(winner)
        if args.qingyun:
            extra.update(platform_sha256=platform.SPEC_HASH, vehicle="Qingyun-2",
                         sensor_sha256=sha256((platform.ROOT / "mid360_torch.py").read_bytes()).hexdigest())
        paired_demo.main(launch, layout_builder=setup, active_pairs=SLOTS, extra=extra)


if __name__ == "__main__":
    main()
