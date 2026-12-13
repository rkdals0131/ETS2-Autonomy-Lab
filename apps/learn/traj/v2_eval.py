"""Hold generated motions fixed and isolate the contribution of predicted traffic delay."""
import argparse
from collections import deque
from pathlib import Path

import numpy as np
import torch

from . import counterfactual, experience, v2_data
from .integrated import value
from .v2 import Driver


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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--follower", type=Path, required=True)
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(1)
    compare(Driver(args.model), counterfactual.load(args.follower), args.runs)
