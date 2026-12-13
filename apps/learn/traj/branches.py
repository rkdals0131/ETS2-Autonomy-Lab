"""Fork recorded city drives at matched states and execute candidate trajectories in sim_city."""
import argparse
import gzip
import json
from pathlib import Path
import sys


def play(prefix, branch):
    case = json.loads(branch.read_text())
    driver = None
    if case.get("resume"):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        import torch
        from traj.v2 import Driver

        torch.set_num_threads(1)
        driver = Driver(case["resume"])
    with prefix.open() as commands:
        for i, line in enumerate(sys.stdin):
            if i < case["index"]:
                if driver and i + driver.past.maxlen > case["index"]:
                    driver.past.append(json.loads(line))
                answer = next(commands).strip()
            elif i == case["index"]:
                scene = json.loads(line)
                if any(scene[k] != value for k, value in case["state"].items()):
                    print('{"policy_error":"branch state differs from recording"}', flush=True)
                    return
                if driver:
                    driver.past.append(scene)
                answer = json.dumps(case["answer"])
            elif driver:
                answer = json.dumps(driver.solve(json.loads(line)))
            else:
                answer = "{}"
            print(answer, flush=True)


def emergency_starts(path, seconds):
    starts = set()
    active = False
    with gzip.open(path) as stream:
        for line in stream:
            row = json.loads(line)
            if row["acc"][0] == 6 and not active:
                starts.add(round(row["t"]-seconds, 3))
            active = row["acc"][0] == 6
    return starts


def plan(args):
    import numpy as np
    import torch
    from . import v2
    from .integrated import tracking_answer

    torch.set_num_threads(1)
    driver = v2.Driver(args.model)
    if driver.uses_plan or not driver.empty_road_filter:
        raise ValueError("use a frozen empty-road ranker without previous-plan inputs")
    out = args.out.resolve()
    out.mkdir(parents=True)
    duration = args.replan_for or args.seconds
    resume = str(args.model.resolve()) if args.replan_for else None
    runs = []
    for run in json.loads((args.source/"plan.json").read_text())["runs"]:
        name = run["name"]
        config = run["args"]
        if run["policy"] != "v2" or "--no-traffic" not in config or "--traj-yaw" not in config:
            raise ValueError("expected empty-road v2 trajectory drives")
        folder = out/name
        folder.mkdir()
        prefix = folder/"answers.jsonl"
        horizon = args.seconds
        end = json.loads((args.source/name/"metrics.json").read_text())["sim_s"]
        starts = emergency_starts(args.source/name/"episode.jsonl.gz", horizon) if args.before_emergency else None
        driver.reset_episode(run["seed"])
        next_t = .2
        cases = []
        with gzip.open(args.source/name/"policy_scenes.jsonl.gz") as stream, prefix.open("w") as commands:
            for i, line in enumerate(stream):
                row = json.loads(line)
                s = row["scene"]
                print(json.dumps(row["answer"], separators=(",", ":")), file=commands)
                t = s["t"]
                if t + horizon > end:
                    break
                if (starts is None and t < next_t - 1e-6) or (starts is not None and round(t, 3) not in starts):
                    driver.past.append(s)
                    continue
                next_t = t + 1.
                obs, state, inputs, actions = driver.propose(s, driver.past)
                driver.past.append(s)
                paths, _, ok = driver.evaluate_candidates(s, obs, state, inputs, actions)
                if ok.sum() < 2:
                    continue
                first = driver.last["choice"]
                xy = paths[:, round(horizon/driver.decoder.cfg.dt)-1, :2]
                difference = np.linalg.norm(xy-xy[first], axis=1)
                second = int(np.where(ok, difference, -np.inf).argmax())
                if difference[second] == 0:
                    continue
                pair = [first, second]
                case = len(cases)
                cases.append(dict(t=t, choice=pair, action=actions[0].numpy()[pair],
                                  paths=paths[pair, 4::5], **{k: v[0].numpy() for k,v in inputs.items()}))
                for j, choice in enumerate(pair):
                    branch = folder/f"{case}-{j}.json"
                    initial = {k: s[k] for k in ("t", "pose", "ego", "stop", "lights", "objects")}
                    branch.write_text(json.dumps(dict(index=i, state=initial, answer=tracking_answer(s, paths[choice]),
                                                      resume=resume)))
                    params = config.copy()
                    params[params.index("--seconds")+1] = str(round(t+duration, 3))
                    runs.append(dict(run, policy="branch", args=params, name=f"{name}-{case}-{j}", phase=1,
                                     prefix=str(prefix), branch=str(branch), dump=False))
                next_t = t + args.interval
        if cases:
            np.savez_compressed(folder/"pairs.npz", **{k: np.stack([r[k] for r in cases]) for k in cases[0]})
        print(name, len(cases), "pairs", "" if starts is None else f"from {len(starts)} emergencies", flush=True)
    (out/"plan.json").write_text(json.dumps(dict(runs=runs, model=str(args.model.resolve()), seconds=duration,
                                                 replan=bool(resume), comparison_s=args.seconds,
                                                 before_emergency=args.before_emergency), indent=2))


if __name__ == "__main__":
    if sys.argv[1:2] == ["play"]:
        play(Path(sys.argv[2]), Path(sys.argv[3]))
    else:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("--source", type=Path, required=True)
        parser.add_argument("--out", type=Path, required=True)
        parser.add_argument("--model", type=Path, required=True)
        parser.add_argument("--seconds", type=float, default=2.)
        parser.add_argument("--interval", type=float, default=8.)
        parser.add_argument("--before-emergency", action="store_true", help="fork --seconds before a logged ACC emergency")
        parser.add_argument("--replan-for", type=float, help="replan after the first tick, run this many seconds from fork")
        args = parser.parse_args()
        if not 0 < args.seconds <= 8 or args.interval <= 0 or any(abs(x*5-round(x*5))>1e-6 for x in (args.interval, args.seconds)):
            parser.error("use positive 0.2 s log intervals within the 8 s plan horizon")
        if args.replan_for is not None and (args.replan_for <= 0 or abs(args.replan_for*5-round(args.replan_for*5))>1e-6):
            parser.error("use a positive multiple of 0.2 s for the replanned window")
        plan(args)
