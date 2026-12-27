"""Change one return flag at a time on a recorded simulator state, before limiting."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from cpu import sensor_link
from platform_model import validate_observation
import render

FIX = HERE/"Fixtures"
CASE = "single_obstacle-50001"
filename = "flag_example.json"


def require(ok, why):
    if not ok:
        raise ValueError(why)


def predict(states, folder):
    """Evaluate the very same exported actor used by the Gazebo simulation adapter."""
    policy = sensor_link.controller
    original = policy.HERE
    try:
        policy.HERE = folder
        policy.actor.cache_clear()
        return [list(sensor_link.action("PPO", x)) for x in states]
    finally:
        policy.HERE = original
        policy.actor.cache_clear()


def infer(obs):
    validate_observation(obs)
    require(obs[13] == obs[0] == 1. and obs[40] == 1. and obs[53] == 0., "Unmatched example")
    keys = [i for i, distance in enumerate(obs[:36]) if distance == 1.]
    batch = [obs]
    for i in keys:
        other = obs.copy()
        other[40+i] = 1.-obs[40+i]
        batch.append(other)
    previous = predict(batch, HERE/"Prior")
    require(all(out == previous[0] for out in previous), "Prior network used flags")
    selected = predict(batch, FIX)
    rounded = lambda values: [round(x, 8) for x in values]
    return dict(prior=rounded(previous[0]), raw=rounded(selected[0]),
                changed=[dict(sector=i, raw=rounded(v), delta=round(math.dist(selected[0],v),8))
                         for i, v in zip(keys, selected[1:], strict=True)])


def source(case, path):
    capture = path/case["case_path"]/"capture"
    require(capture.resolve().is_relative_to(path.resolve()), "Outside the study")
    ticks = (capture/"decisions.jsonl").read_bytes().splitlines()
    d = json.loads(ticks[42])
    p = json.loads((capture/"power.json").read_bytes())
    require(d["i"] == 43 and round(d["nav_s"], 4) == 4.204 and p["sha256"] == case["log_sha256"]
            and hashlib.sha256((capture/p["ulog"]).read_bytes()).hexdigest() == p["sha256"], "Unexpected source")
    out = infer(d["obs"])
    require(math.dist(out["raw"], d["raw"]) < 1.e-7 and not d["guard"], "Actor mismatch")
    return dict(schema="flag-example/1", layout=CASE, tick=d["i"], time_s=4.204,
                log_sha256=case["log_sha256"], actor_sha256=hashlib.sha256((FIX/"actor_v2.json").read_bytes()).hexdigest(),
                obs=d["obs"], feedforward=[round(v,8) for v in d["ff"]], **out)


def verify(sample, case):
    require(sample["schema"] == "flag-example/1" and case["layout"] == sample["layout"] == CASE
            and sample["log_sha256"] == case["log_sha256"] and case["method"] == "PPO"
            and sample["actor_sha256"] == hashlib.sha256((FIX/"actor_v2.json").read_bytes()).hexdigest(),
            "Different flight or policy")
    obs = sample["obs"]
    actual = infer(obs)
    require(all(sample[k] == v for k, v in actual.items()), "Incorrect one-flag result")
    require(sample["time_s"] == 4.204 and sample["tick"] == 43 and len(sample["feedforward"]) == 2
            and math.hypot(*sample["feedforward"]) <= 1.00001, "Invalid sample identity")
    expected = [-1 if not obs[40+i] else 600 if obs[i] == 1. else min(599, round(600 * obs[i]))
                for i in range(36)]
    require(case["scans_cm"][14] == [sample["time_s"], *expected], "Observed scan does not match the example")


def run(args):
    case, = (v for v in render.extract(FIX/"Review.html")["gazebo"]["cases"]
             if v["method"] == "PPO" and v["layout"] == CASE)
    target = FIX/filename
    record = source(case, args.study.resolve()) if args.study else json.loads(target.read_bytes())
    verify(record, case)
    if args.study and not args.check:
        with target.open("x", encoding="ascii", newline="\n") as stream:
            json.dump(record,stream,allow_nan=False,indent=2)
            stream.write("\n")
    else:
        require(record == json.loads(target.read_bytes()), "Changed example")
    print("Verified",len(record["changed"]),"single-flag probes on one observed state.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, help="Check against the private source campaign")
    parser.add_argument("--check",action="store_true")
    run(parser.parse_args())
