"""Recorded rear-vehicle encounters, projected onto C1 lanes. Diagnostic counterfactuals only."""
from collections import Counter
import json
import math
import tempfile
import sys

import numpy as np

from city_vec import CityVec
from city_strips import ROOT

sys.path.insert(0, str(ROOT/"apps/learn"))
from traj import v3_stage5_branches as branches
from traj.v3_driver import V3Driver


def encounter(pool, event, area, style, folder):
    x, y, h, v = event["pose"]
    _, u, w, angle, speed, length = event["rear"]
    # CityTraffic.inject uses the front bumper. GT positions denote box centres.
    px, py = u + length*.5*math.cos(angle), w + length*.5*math.sin(angle)
    spec = (f"pos={px},{py},{math.degrees(angle)};at=0;length={length};"
            f"speed={speed*3.6};initial={speed*3.6}")
    args = branches.loop.parity_args(["--graph", str(area), "--start", f"{x},{y},{math.degrees(h)}",
               "--start-speed", str(v*3.6), "--seconds", "39", "--no-traffic", "--no-goal",
               "--inject", spec, "--ai-style", style, "--out", str(folder)])
    pool.configure(16, args, hybrid=False)
    if not pool.step_until_policy(slots=[16]):
        return None
    scene = pool.scene(16)
    if not any(a[8] == 900001 for a in scene["objects"]):
        return None
    return scene


def compare_inputs(live, direct, pool, scene):
    """Compare serialization at the same policy tick, before either action is submitted."""
    live.reset_episode(0)
    answer = live.solve(scene)
    direct.enqueue_pool(pool)
    actions = direct.collect()
    expected = answer["controls"]
    applied = actions.answer(scene, 0)["controls"]
    return dict(tensor_max=float(np.max(np.abs(live.rows-direct.rows))),
                choice_same=live.last["choice"] == int(actions.choice[0]),
                **{k: float(np.mean(np.abs(np.subtract(expected[k], applied[k]))))
                   for k in ("steer", "accel")})


def rear_response(driver, event, area, out, pair=None):
    """Replay the signal request with a RAW controller. Keep losses separate from non-braking."""
    results = {}
    for style in ("normal", "assertive"):
        with tempfile.TemporaryDirectory(dir=out) as dest, CityVec(17, threads=1) as pool:
            scene = encounter(pool, event, area, style, dest)
            if scene is None:
                return None
            start = scene["pose"]
            if pair and style == "normal":
                results["inputs"] = compare_inputs(*pair, pool, scene)
            while scene["t"] < event["dt"]-.05:
                driver.enqueue_pool(pool)
                actions = driver.collect()
                actions.lever[:] = actions.intent[:] = event["lever"]
                actions.submit(pool)
                if not driver.request(pool, [16]):
                    return None
                scene = pool.scene(16)
            rear = next((a[3] for a in scene["objects"] if a[8] == 900001), None)
            if rear is None:
                return None
            results[style] = rear
    return dict(t=event["t"], initial=event["rear"][4], observed=event["after"],
                spawn_error_m=math.dist(start[:2], event["pose"][:2]), **results)


def compare(driver, decoder, event, area, out):
    """Freeze the RAW proposals and compare the post-8s Stage 5 continuation labels."""
    results = {}
    for style in ("normal", "assertive"):
        folder = out/style
        with CityVec(17, threads=4) as pool:
            scene = encounter(pool, event, area, style, folder/"source")
            if scene is None:
                return dict(error="lost actor or start")
            if style == "normal":
                start = scene["pose"]
                driver.enqueue_pool(pool)
                actions = driver.collect()
                paths = driver.result["paths"][0, :, :, :4].float().cpu().numpy()
                angle = decoder.states(scene, actions.commands[0])[-1].numpy()
                controls = np.stack((angle/branches.planner.WHEEL_PER_APPLIED,
                                     actions.commands[0,:, :, 1]), axis=-1).astype("f")
                selected = int(actions.choice[0])
            elif scene["pose"] != start:
                raise ValueError("Different spawn poses")
            batch = {}
            for k in range(16):
                dest = folder/str(k)
                pool.snapshot_copy(16, k, out=dest, duration=38.)
                path = paths[k].astype(float)
                path[:, :2] = branches.road.to_world(start, path[:, :2])
                path[:, 2] += start[2]
                batch[k] = path, controls[k], dest
            branches.play(pool, driver, batch, Counter())
        values, reasons = [], []
        rear = None
        for k in range(16):
            dest = folder/str(k)
            with (dest/"post.jsonl").open() as f:
                samples = list(map(json.loads, f))
            if samples:
                value, reason = branches.data.Outcome({}, dest, samples).post(0.)
            else:
                value, reason = None, "no continuation"
            values.append(value)
            reasons.append(reason)
            if k == selected:
                with (dest/"episode.jsonl").open() as f:
                    frame = min(map(json.loads, f), key=lambda r: abs(r["t"]-event["dt"]))
                if abs(frame["t"]-event["dt"]) < .15:
                    rear = next((a[6] for a in frame["ai"] if a[0] == 900001), None)
        results[style] = dict(values=values, reasons=reasons, rear=rear)
    ranked, flips = ordering(results)
    return dict(event=event, selected=selected, spawn_error_m=math.dist(start[:2], event["pose"][:2]),
                ranked=ranked, flips=flips, **results)


def ordering(results):
    ranked = flips = 0
    for k in range(16):
        for j in range(k):
            pairs = [(r["values"][k], r["values"][j]) for r in results.values()]
            if all(a is not None and b is not None and a != b for a,b in pairs):
                ranked += 1
                flips += (pairs[0][0] > pairs[0][1]) != (pairs[1][0] > pairs[1][1])
    return ranked, flips
