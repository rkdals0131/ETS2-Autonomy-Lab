"""Separate proposal coverage from selection on empty roads, or isolate traffic delay."""
import argparse
from collections import deque
from pathlib import Path

import numpy as np
import torch

from . import counterfactual, experience, road_teacher, v2_data
from .integrated import value
from .v2 import Driver, transition_cost


def compare(driver, follower, runs):
    results = []
    error = np.zeros(3)
    counts = np.zeros(2)
    for folder in runs:
        past = deque(maxlen=21)
        for scene, answer, later in experience.windows(folder/"policy_scenes.jsonl.gz", 1., past):
            plans, response, obs = driver.predict(scene, past)
            y = v2_data.evaluate(experience.future(scene, later), obs, plans[:, 4::5], follower)
            outcomes = y["outcome"]
            scores = value(torch.as_tensor(outcomes)).numpy()
            last = driver.last
            base = np.asarray(last["scores"]) + np.asarray(last["delay_m"])/v2_data.GRID.horizon
            exact = (base - outcomes[:, -2]/v2_data.GRID.horizon).argmax()
            choices = [last["without_response"], last["choice"], exact, scores.argmax()]
            results.append(np.column_stack((choices, scores[choices], outcomes[choices, 2] > 0,
                                            outcomes[choices, 1] > 0)))

            _, actor, _, predicted = response
            ids = actor.numpy()
            seen = y["valid"][ids, -1]
            ref = y["shift"][:, ids, -1].T[seen]
            pred = predicted.numpy()[seen, :, -1]
            active = np.ptp(ref, axis=1) > 0
            ref = ref - ref.mean(1, keepdims=True)
            pred = pred - pred.mean(1, keepdims=True)
            counts += [active.sum(), (~active).sum()]
            for j, residual in enumerate((ref[active], (ref-pred)[active], pred[~active])):
                error[j] += np.abs(residual).mean(1).sum()
    rows = np.stack(results)
    print("scenes", len(rows), "changed vs no delay, mean value, contact and stop cost counts")
    for name, row in zip(("none", "predicted", "teacher delay", "best after replay"), rows.transpose(1,0,2)):
        print(name, int((row[:, 0] != rows[:, 0, 0]).sum()), round(row[:, 1].mean(), 4), row[:, 2:].sum(0))
    denom = counts[[0,0,1]]
    print("actor-scenes with/without shift", counts, "centered MAE (m), null, predicted, inactive",
          np.divide(error, denom, out=np.full(3, np.nan), where=denom > 0))


@torch.inference_mode()
def fixed_search(net, path, plan_runs=None):
    """Compare selectors without changing the actions, dynamics or eligible set."""
    from .v2_train import load

    d = load([path], "cpu", True, plan_runs)
    ok = d["eligible"]
    compare = ok.sum(1) > 1
    print(path.name, "with a choice", int(compare.sum()), "of", len(ok))
    if not compare.any():
        return
    d = {k: x[compare] for k, x in d.items()}
    ok = d["eligible"]
    teacher = value(d["outcome"]).masked_fill(~ok, -torch.inf)
    scene = net.encode(d)
    base, _, _, _ = net.assess(scene, d, d["action"], d["paths"])
    selectors = {"network": base, "progress": d["outcome"][..., 0]}
    if plan_runs:
        penalty = transition_cost(d, d["paths"])
        if net.replan is not None:
            masked = dict(d, previous_plan=torch.zeros_like(d["previous_plan"]))
            selectors["no history"] = net.assess(scene, masked, d["action"], d["paths"])[0]
        selectors["explicit cost"] = selectors.get("no history", base) - penalty
    for name, scores in selectors.items():
        choice = scores.masked_fill(~ok, -torch.inf).argmax(1, keepdim=True)
        gap = teacher.amax(1) - teacher.gather(1, choice).squeeze(1)
        print(name, "optimal", int((gap == 0).sum()), "mean / p95 teacher regret",
              round(gap.mean().item(), 5), round(gap.quantile(.95).item(), 5))
        if plan_runs:
            adjusted = teacher - penalty
            regret = adjusted.amax(1) - adjusted.gather(1, choice).squeeze(1)
            print("changed vs network", int((choice[:, 0] != base.masked_fill(~ok, -torch.inf).argmax(1)).sum()),
                  "mean transition cost / adjusted regret",
                  round(penalty.gather(1, choice).mean().item(), 5), round(regret.mean().item(), 5))


def empty_road(driver, folder):
    past = deque(maxlen=21)
    rows = []
    history = v2_data.recorded_plans(folder) if driver.uses_plan else None
    for scene, _, later in experience.windows(folder/"policy_scenes.jsonl.gz", 1., past):
        sample = experience.future(scene, later)
        if sample["objects"] or sample["objects_future"]:
            raise ValueError("expected an empty road")
        obs, state, d, actions = driver.propose(scene, past)
        if history is not None:
            d["previous_plan"] = torch.from_numpy(history[np.float32(scene["t"])])[None]
        paths, checks = road_teacher.inspect_plans(driver.decoder, scene, actions[0].numpy())
        driver.rank(state, d, actions, paths)
        chosen = driver.last["choice"]
        y = v2_data.evaluate(sample, obs, paths[:, 4::5], None)["outcome"]
        ok = road_teacher.eligible(checks, *y[:, 1:3].T)
        rows.append([not ok.any(), ok.any() and not ok[chosen], ok[chosen],
                     checks["excess_m"][chosen] > 0, checks["edge_m"][chosen] > 0,
                     y[chosen, 1] > 0, checks["over_m"][chosen], y[chosen, 0]])
    if rows:
        a = np.asarray(rows)
        print(folder.name, len(a), "raw network: none / missed / chosen, excess / edge / stop",
              a[:, :6].sum(0).astype(int), "mean over / progress (m)", a[:, 6:].mean(0).round(2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--follower", type=Path)
    mode.add_argument("--empty-road", action="store_true")
    mode.add_argument("--fixed-search", action="store_true", help="rank saved empty-road NPZ candidates")
    parser.add_argument("--plan-runs", type=Path, action="append", help="episode root for previous-plan comparisons")
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(1)
    driver = Driver(args.model)
    if args.fixed_search:
        if driver.net.replan is not None and not args.plan_runs:
            parser.error("temporal ranking requires --plan-runs for the saved search")
        for path in args.runs:
            fixed_search(driver.net, path, args.plan_runs)
    elif args.empty_road:
        for folder in args.runs:
            empty_road(driver, folder)
    else:
        if driver.empty_road_filter:
            parser.error("empty-road checkpoints cannot evaluate traffic")
        compare(driver, counterfactual.load(args.follower), args.runs)
