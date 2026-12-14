"""Final road-model diagnostics, independent of the simulator's decision feedback."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch

from mppi.planner import warm_scenes
from . import v3_teacher as teacher
from .v3_bench import used_mib
from .v3_driver import V3Driver
from .v3_obs import SHAPES, bodies
from .v3_road_train import OUT, replay_frames


def regression(run):
    """Pass only the shared A+C weights to the original recording evaluator."""
    from . import v3_eval
    checkpoint = torch.load(run/"best.pt", map_location="cpu", weights_only=True)
    p0 = torch.load(OUT/"fit/best.pt", map_location="cpu", weights_only=True)
    weights = {key: checkpoint["model"][key] for key in p0["model"]}
    dest = run/"p0-check"
    dest.mkdir(exist_ok=True)
    torch.save(dict(model=weights, epoch=checkpoint["stats"]["epoch"], train=p0["train"], val=p0["val"]),
               dest/"best.pt")
    v3_eval.evaluate(argparse.Namespace(run=dest, role="regression", root=OUT, baseline=v3_eval.ROOT))


def replay(driver):
    decoder = teacher.CoupledDecoder()
    n = available = legal = 0
    failures = np.zeros(4, int)
    for scene, obs in replay_frames(1):
        action, _, _, _, controls = driver.infer(obs)
        w = teacher.observe(decoder, scene)
        safety = teacher.evaluate(decoder, scene, w, controls).safety
        valid = (safety >= 1.).all(1)
        n += 1
        legal += int(valid[action])
        available += int(valid.any())
        failures += safety[action] < 1.
    return dict(n=n, legal=legal, available=available, violations=failures.tolist())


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


def turn(driver):
    rigs = []
    scenes = warm_scenes()
    for idx in (3, 0, 6):
        body = np.zeros(SHAPES["rig_bodies"], np.float32)
        bodies(scenes[idx]["ego"], body)
        rigs.append(body)
    rows = []
    for file in sorted(Path("runs/v3-collection/train/s42-drive4-rb-single").glob("grid-*.npz")):
        with np.load(file) as data:
            winners = data["paths"][data["offsets"][:-1]+data["winner"]]
            frames = {k: data[k] for k in SHAPES}
        for i, winner in enumerate(winners):
            # The teacher's path selects bends independently of all three predictions.
            if not radius(winner) <= 50.:
                continue
            obs = {k: frames[k][i] for k in frames}
            radii = []
            for body in rigs:
                obs["rig_bodies"] = body
                obs["poses"][1:5, :2] = body[:, :2]
                obs["poses"][1:5, 2] = 0.
                radii.append(radius(driver.infer(obs)[2]))
            rows.append(radii)
    radii = np.array(rows).reshape(-1, 3)
    common = radii[np.isfinite(radii).all(-1)]
    result = dict(turns=len(rows), comparable=len(common))
    if len(common):
        result.update(medians_m=np.median(common, axis=0).tolist(),
                      increasing=int((np.diff(common, axis=1) > 0).all(1).sum()),
                      double_wider=int((common[:, 2] > common[:, 0]).sum()))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("task", choices=("regression", "diagnose"))
    args = parser.parse_args()
    if args.task == "regression":
        regression(args.run)
    else:
        before = used_mib()
        model = V3Driver(args.run/"best.pt")
        model.warm()
        report = dict(turn=turn(model), device_delta_mib=used_mib()-before)
        print(report, flush=True)
        report["replay"] = replay(model)
        print(report, flush=True)
        (args.run/"road.json").write_text(json.dumps(report, indent=2))
