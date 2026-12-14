"""Final road-model diagnostics, independent of the simulator's decision feedback."""
import argparse
from collections import deque
import gzip
import json
from pathlib import Path

import numpy as np
import torch

from mppi.planner import warm_scenes
from . import v3_teacher as teacher
from .v3_bench import used_mib
from .v3 import V3
from .v3_driver import V3Driver
from .v3_obs import SHAPES, bodies, observe
from .v3_road_train import OUT, replay_frames
from .v3_road_data import CACHE, decision_metrics, safety_legal, summarize_decisions


@torch.inference_mode()
def alignment(run):
    """Measure misses among violations and false positives among safe candidates."""
    from .v3_road_data import FeatureCache
    from mppi import road
    rng = np.random.default_rng(0)
    decoder = teacher.CoupledDecoder()
    # Capture once for the largest lattice, ignoring padding in every metric.
    cache = FeatureCache(128, batch=1)
    paths = np.zeros((1, 128, 80, 4), np.float32)
    controls = np.zeros((1, 128, 80, 2), np.float32)
    rows = []
    for file in sorted(Path("runs/v3-step0/teacher-r3").glob("*/policy_scenes.jsonl.gz")):
        with gzip.open(file) as stream:
            for i, line in enumerate(stream):
                if i % 10:
                    continue
                row = json.loads(line)
                scene = row["scene"]
                w = teacher.observe(decoder, scene)
                u = teacher.lattice(decoder, scene, w, row["answer"], rng)
                y = teacher.evaluate(decoder, scene, w, u)
                paths[0, :len(u)] = y.paths
                controls[0, :len(u)] = u
                obs = {k: v[None] for k, v in observe(scene)[0].items()}
                f = cache(obs, paths, controls)[0, :len(u)]
                violations = np.column_stack(((f[:, 5] > .05) | (f[:, 15] > 0),
                                              (f[:, 6] > 0) | (f[:, 7] > 0), f[:, 8] > 0))
                # Recover the continuous excess directly, including candidates whose
                # teacher safety score underflows or rounds to 1.
                progress = teacher.road_teacher.project(w.pf, y.paths[..., :2])[0]
                v = scene["ego"]["v"]
                cap = w.cap
                if v > np.interp(0., w.pf.s, cap):
                    cap, _ = road.decel_floor(cap, w.pf.s, 0., v, scene, w.stop_decel)
                excess = np.maximum(y.paths[..., 3]-np.interp(progress, w.pf.s, cap), 0).sum(1)*.1
                rows.append(np.column_stack((y.safety[:, 1:] < 1., violations,
                                             y.quality[:, 0], f[:, 9], excess, f[:, 8])))
    data = np.concatenate(rows)
    run.mkdir(parents=True, exist_ok=True)
    report = dict(frames=len(rows), candidates=len(data), route_prog=np.corrcoef(data[:, 6:8].T)[0, 1],
                  excess=np.corrcoef(data[:, 8:10].T)[0, 1])
    for j, key in enumerate(("drivable", "signal", "speed_curve")):
        y, pred = data[:, j].astype(bool), data[:, j+3].astype(bool)
        report[key] = dict(violations=int(y.sum()), missed=int((y & ~pred).sum()),
                           false_positive=int((~y & pred).sum()), miss_rate=(~pred[y]).mean(),
                           false_rate=pred[~y].mean())
    print(report)
    (run/"alignment-wide.json").write_text(json.dumps(report, indent=2))


def standalone(checkpoint):
    before = used_mib()
    driver = V3Driver(checkpoint)
    driver.warm()
    times = []
    for file in sorted(Path("runs/v3-step0/teacher-r3").glob("*/policy_scenes.jsonl.gz")):
        driver.reset_episode(0)
        with gzip.open(file) as stream:
            for _ in range(120):
                driver.solve(json.loads(next(stream))["scene"])
                times.append(driver.last["inference_ms"])
    report = dict(calls=len(times), median_p99_max_ms=np.percentile(times, [50, 99, 100]).tolist(),
                  device_delta_mib=used_mib()-before, allocated=torch.cuda.max_memory_allocated()/2**20,
                  reserved=torch.cuda.max_memory_reserved()/2**20)
    print(report)
    (checkpoint.parent/"standalone.json").write_text(json.dumps(report, indent=2))


def regression(run, preflight=False):
    """Pass only the shared A+C weights to the original recording evaluator."""
    from . import v3_eval
    p0 = torch.load(OUT/"fit/best.pt", map_location="cpu", weights_only=True)
    if preflight:
        torch.manual_seed(0)
        net = V3()
        net.load_p0(p0)
        model, epoch = net.state_dict(), p0["epoch"]
        dest = run/"preflight"
        dest.mkdir(parents=True, exist_ok=True)
        torch.save(dict(model=model), dest/"untrained.pt")
    else:
        checkpoint = torch.load(run/"best.pt", map_location="cpu", weights_only=True)
        model, epoch = checkpoint["model"], checkpoint["stats"]["epoch"]
        dest = run/"p0-check"
        dest.mkdir(exist_ok=True)
    weights = {key: model[key] for key in p0["model"]}
    torch.save(dict(model=weights, epoch=epoch, train=p0["train"], val=p0["val"]),
               dest/"best.pt")
    v3_eval.evaluate(argparse.Namespace(run=dest, role="regression", root=OUT, baseline=v3_eval.ROOT))


def replay(driver):
    decoder = teacher.CoupledDecoder()
    decisions = []
    failures = np.zeros(4, int)
    for scene, obs, prior in replay_frames(1):
        action, _, _, _, controls = driver.infer(obs)
        w = teacher.observe(decoder, scene)
        labels = teacher.evaluate(decoder, scene, w, controls, prior)
        decisions.append(decision_metrics(labels.safety, labels.score, action))
        failures += labels.safety[action] < 1.
    return dict(**summarize_decisions(decisions), strict_violations=failures.tolist())


@torch.inference_mode()
def dev_heads(model):
    """Score the original diverse candidates. Padded slots have no labels or rank."""
    actual, predicted, decisions = [], [], []
    for file in sorted((CACHE/"dev").glob("*.npz")):
        with np.load(file) as data:
            x = {key: torch.from_numpy(data[key]).cuda() for key in (*SHAPES, "paths", "request", "features")}
            use, y = data["present"], data["labels"]
        heads, scores = model.scorer(x["paths"], x["request"], model.encoder(x), x["features"])
        actual.append(y[use][:, :8])
        predicted.append(heads.cpu().numpy()[use, :8])
        for valid, labels, values in zip(use, y, scores.cpu().numpy()):
            chosen = values[valid].argmax()
            decisions.append(decision_metrics(labels[valid, :4], labels[valid, 8], chosen))
    a, b = np.concatenate(actual).astype(float), np.concatenate(predicted).astype(float)
    report = dict(candidates=len(a), **summarize_decisions(decisions))
    for name, truth, output in zip(("col", "driv", "sig", "spd", "prog", "comf", "court", "cont"), a.T, b.T):
        corr = np.corrcoef(truth, output)[0, 1] if truth.std() and output.std() else None
        report[name] = dict(mae=np.abs(truth-output).mean(), corr=corr)
    return report


def radius(path, distance=25.):
    # Compare at equal distance along the path, independent of differences in speed.
    xy = np.vstack(([0., 0.], path[:, :2]))
    s = np.r_[0., np.linalg.norm(np.diff(xy, axis=0), axis=1).cumsum()]
    if s[-1] < distance:
        return np.nan
    a, b = np.array([np.interp([distance/2, distance], s, col) for col in xy.T]).T
    area2 = abs(a[0]*b[1]-a[1]*b[0])
    if area2 == 0:
        return np.inf
    return np.linalg.norm(a)*np.linalg.norm(b)*np.linalg.norm(a-b)/(2*area2)


def narrow_turns():
    """Keep paired scenes on which the frozen lattice itself prefers a wider B-double arc."""
    decoder = teacher.CoupledDecoder()
    double = warm_scenes()[6]["ego"]["trailer"]
    samples = []
    for file in sorted(Path("runs/v3-step0/mppi").glob("*/policy_scenes.jsonl.gz")):
        with gzip.open(file) as stream:
            for i, line in enumerate(stream):
                row = json.loads(line)
                mp = row["answer"]
                if not radius(np.asarray(mp["traj"])[2:, 1:3]) <= 50.:
                    continue
                scene = row["scene"]
                turns = []
                for trailer in (None, scene["ego"]["trailer"], double):
                    ego = dict(scene["ego"], hitch=0.)
                    if trailer:
                        ego["trailer"] = trailer
                    else:
                        ego.pop("trailer", None)
                    raw = dict(scene, ego=ego)
                    world = teacher.observe(decoder, raw)
                    u = teacher.lattice(decoder, raw, world, mp, np.random.default_rng(i))
                    labels = teacher.evaluate(decoder, raw, world, u)
                    k = labels.score.argmax()
                    turns.append(radius(labels.paths[k]) if labels.score[k] > 0 else np.nan)
                    if trailer is None:
                        solo = k
                # All three lattices use the same command ordering. A partial edge score
                # isolates actual sweeping clearance from an unobserved tail (zero score).
                if np.isfinite(turns).all() and turns[0] <= 50. and turns[2] > turns[0]:
                    samples.append(dict(file=file.parent.name, index=i, t=scene["t"], radii=turns,
                                        edge=bool(0 < labels.safety[solo, 1] < 1)))
    return samples


def turn(driver, samples):
    rigs = []
    scenes = warm_scenes()
    for idx in (3, 0, 6):
        body = np.zeros(SHAPES["rig_bodies"], np.float32)
        bodies(scenes[idx]["ego"], body)
        rigs.append(body)
    for file in sorted(Path("runs/v3-step0/mppi").glob("*/policy_scenes.jsonl.gz")):
        selected = {row["index"]: row for row in samples if row["file"] == file.parent.name}
        if not selected:
            continue
        history = deque(maxlen=21)
        with gzip.open(file) as stream:
            for i, line in enumerate(stream):
                scene = json.loads(line)["scene"]
                if i in selected:
                    obs, _ = observe(scene, history)
                    radii, distances, near, speeds = [], [], [], []
                    for body in rigs:
                        obs["rig_bodies"] = body
                        obs["poses"][1:5, :2] = body[:, :2]
                        obs["poses"][1:5, 2] = 0.
                        path = driver.infer(obs)[2]
                        distances.append(float(np.linalg.norm(np.diff(path[:, :2], axis=0, prepend=[[0., 0.]]), axis=1).sum()))
                        speeds.append(float(path[-1, 3]))
                        r = radius(path, 10.)
                        near.append(r if np.isfinite(r) else None)
                        r = radius(path)
                        radii.append(r if np.isfinite(r) else None)
                    selected[i].update(student=radii, near_10m=near, distance_m=distances, end_mps=speeds)
                history.append(scene)
    return samples


def munich(driver):
    """Freeze the centreline at the through lane, suppress the lever and previous plan."""
    decoder = teacher.CoupledDecoder()
    file = next(Path("runs/v3-step0/teacher").glob("*munchen*/policy_scenes.jsonl.gz"))
    history = deque(maxlen=21)
    rows, decisions = [], []
    with gzip.open(file) as stream:
        for line in stream:
            s = json.loads(line)["scene"]
            if s["t"] > 170.:
                break
            s["ego"]["lever"] = 0.
            if s["t"] >= 160.1:
                lanes = {lane["rel"]: lane for lane in reversed(s["lanes"])
                         if lane.get("rel") is not None and lane["pts"][0][0] < 0 < lane["pts"][-1][0]}
                s["route"] = lanes[0]["pts"]
                o, _ = observe(s, history)
                k, _, _, _, u = driver.infer(o)
                labels = teacher.evaluate(decoder, s, teacher.observe(decoder, s), u)
                right = np.array(lanes[1]["pts"])
                x, y = labels.paths[:, 39, :2].T
                offset = y-np.interp(x, right[:, 0], right[:, 1])
                hit = (abs(offset) < lanes[1]["width_m"]/2) & (x <= right[-1, 0]) & (x > 0)
                legal = (labels.safety >= 1).all(1)
                safe = safety_legal(labels.safety)
                best = labels.score.argmax()
                decisions.append(decision_metrics(labels.safety, labels.score, k))
                rows.append([hit.any(), (hit & legal).any(), hit[k], hit[k] and legal[k],
                             (hit & safe).any(), hit[k] and safe[k], hit[best] and safe[best]])
            history.append(s)
    names = ("right_available", "strict_right_available", "right", "strict_right",
             "safe_right_available", "safe_right", "teacher_safe_right")
    return dict(**summarize_decisions(decisions), **dict(zip(names, np.sum(rows, axis=0).tolist())))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("task", choices=("regression", "diagnose", "corners", "alignment", "p0", "standalone"))
    args = parser.parse_args()
    if args.task == "alignment":
        alignment(args.run)
    elif args.task == "corners":
        cases = narrow_turns()
        print(len(cases), "paired turns,", sum(row["edge"] for row in cases), "with clearance loss")
        (args.run/"turns.json").write_text(json.dumps(cases, indent=2))
    elif args.task in ("regression", "p0"):
        regression(args.run, args.task == "p0")
    elif args.task == "standalone":
        standalone(args.run)
    else:
        before = used_mib()
        model = V3Driver(args.run/"best.pt")
        model.warm()
        samples = json.loads((CACHE/"turns.json").read_text())
        (args.run/"turns.json").write_text(json.dumps(turn(model, samples), indent=2))
        report = dict(munich=munich(model), device_delta_mib=used_mib()-before)
        report["dev"] = dev_heads(model.net)
        print(report, flush=True)
        report["replay"] = replay(model)
        print(report, flush=True)
        (args.run/"road.json").write_text(json.dumps(report, indent=2))
