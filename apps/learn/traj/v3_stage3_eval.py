"""RAW student replay and Stage 3 closed-loop plans on the Dev-Val partition."""
import argparse
from collections import deque
import gzip
import json
import shutil
from pathlib import Path

import numpy as np
import torch

from mppi import road
from . import v3_teacher as teacher
from .v3_collect import DEV
from .v3_driver import V3Driver
from .v3_obs import observe
from .v3_road_data import decision_metrics, summarize_decisions
from .v3_stage3_train import RUN_ROOT, V2
from .v3_traffic import DEV_RUN


def drives(traffic):
    if traffic:
        return V2/DEV_RUN, json.loads((V2/f"{DEV_RUN}_traffic.json").read_text())["runs"]
    source = Path("runs/v3-step0")
    return source/"teacher-r3", json.loads((source/"teacher.json").read_text())["runs"]


def frames(traffic, stride):
    base, rows = drives(traffic)
    for row in rows:
        if row["strip"] not in DEV:
            raise ValueError(row["strip"])
        past = deque(maxlen=21)
        plan = None
        with gzip.open(base/row["name"]/"policy_scenes.jsonl.gz") as f:
            for j, line in enumerate(f):
                record = json.loads(line)
                scene = record["scene"]
                if j % stride == 0:
                    obs, _ = observe(scene, past, plan)
                    prior = None
                    if plan:
                        old, path = plan
                        path = np.asarray(path)
                        xy = np.column_stack([np.interp(np.arange(1, 81)*.1, path[:, 0], col)
                                              for col in path[:, 1:3].T])
                        prior = old["t"], road.to_world(old["pose"], xy)
                    yield scene, obs, prior
                past.append(scene)
                plan = scene, record["answer"]["traj"]


@torch.inference_mode()
def replay(run, stride=20, checkpoint="best.pt"):
    driver = V3Driver(run/checkpoint)
    driver.capture()
    decoder = teacher.CoupledDecoder()
    results = {}
    for role in ("traffic", "empty"):
        decisions = []
        collisions = 0
        for scene, obs, prior in frames(role == "traffic", stride):
            choice, _, _, _, controls = driver.infer(obs)
            w = teacher.observe(decoder, scene)
            r = teacher.evaluate(decoder, scene, w, controls, prior)
            decisions.append(decision_metrics(r.safety, r.score, choice))
            collisions += int(r.safety[choice, 0] == 0)
        results[role] = dict(**summarize_decisions(decisions), collisions=collisions)
        print(role, results[role], flush=True)
    return results


def replay_key(result):
    traffic, empty = result["traffic"], result["empty"]
    if empty["collisions"] or empty["safety_legal"]/empty["n"] < .95:
        return None
    return (-traffic["collisions"], -traffic["mean_regret"], traffic["safety_legal"]/traffic["n"])


def select_epoch(run):
    history = json.loads((run/"history.json").read_text())
    eligible = [s for s in history if (run/f"epoch-{s['epoch']}.pt").exists()]
    top = sorted(eligible, key=lambda s: -s["comp"])[:3]
    if history[-1] in eligible and history[-1] not in top:
        top[-1] = history[-1]
    results = {}
    ranked = {}
    for s in top:
        epoch = s["epoch"]
        result = replay(run, checkpoint=f"epoch-{epoch}.pt")
        results[epoch] = dict(comp=s["comp"], c7=s["c7"], replay=result)
        key = replay_key(result)
        if key is not None:
            ranked[epoch] = key
    selected = max(ranked, key=ranked.get) if ranked else None
    (run/"epoch-selection.json").write_text(json.dumps(dict(selected=selected, candidates=results), indent=2))
    if selected is None:
        raise RuntimeError("No eligible checkpoint passed empty-road RAW replay")
    shutil.copyfile(run/f"epoch-{selected}.pt", run/"best.pt")
    (run/"raw-replay.json").write_text(json.dumps(results[selected]["replay"], indent=2))


def select_round():
    candidates = {}
    for name in ("r0_s3", "r1_s3"):
        record = json.loads((RUN_ROOT/name/"epoch-selection.json").read_text())
        epoch = record["selected"]
        candidates[name] = dict(epoch=epoch, **record["candidates"][str(epoch)])
    chosen = max(candidates, key=lambda k: (replay_key(candidates[k]["replay"]), -candidates[k]["c7"]["minADE4"]))
    with (RUN_ROOT/"selected.json").open("x") as f:
        json.dump(dict(selected=chosen+"/best.pt", candidates=candidates), f, indent=2)


def plans(run):
    for traffic in (False, True):
        _, rows = drives(traffic)
        group = "traffic" if traffic else "empty"
        for name in ("raw", "hybrid"):
            plan = []
            for row in rows:
                if row["strip"] not in DEV:
                    raise ValueError(row["strip"])
                opt = "--v3-audit" + (" --v3-hybrid" if name == "hybrid" else "")
                plan.append(dict(row, policy="v3", model=str((run/"best.pt").resolve()),
                                 dump=True, neural_args=opt, name=row["base"]+"__"+name))
            with (RUN_ROOT/f"{group}-{name}.json").open("x") as f:
                json.dump(dict(runs=plan), f, indent=1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("replay", "plans"))
    parser.add_argument("round", type=int, choices=(0, 1, 2))
    args = parser.parse_args()
    torch.set_num_threads(1)
    run = RUN_ROOT/f"r{args.round}_s3"
    if args.task == "plans":
        plans(run)
    else:
        print(replay(run))
