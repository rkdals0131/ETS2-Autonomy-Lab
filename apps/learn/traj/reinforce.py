"""One on-policy REINFORCE update of a frozen trajectory model's mode selector."""
import argparse
import gzip
import json
from pathlib import Path

import numpy as np
import torch

from . import nets, scene, student


def rollout(folder, grid):
    metrics = json.loads((folder / "metrics.json").read_text(encoding="utf-8"))
    actions, observations, remaining = [], [], []
    with gzip.open(folder / "policy_scenes.jsonl.gz", "rt", encoding="utf-8") as f:
        for line in f:
            tick = json.loads(line)
            state = scene.finite_scene(tick["scene"])
            actions.append(tick["answer"]["student_action"])
            observations.append(student.observation(state, grid))
            if state.get("goal"):
                remaining.append(state["goal"]["d_m"])
    if len(remaining) != len(actions):
        raise ValueError(f"No continuous route progress in {folder}")
    progress = remaining[0] - remaining[-1]
    if metrics["collisions"] or metrics["red_violations"]:
        progress = min(0., progress)
    inputs = [torch.as_tensor(np.stack(x), dtype=torch.float32) for x in zip(*observations)]
    return inputs, torch.tensor(actions), progress


def update(args):
    if args.out.resolve() == args.prior.resolve():
        raise ValueError("Keep the on-policy checkpoint separate")
    torch.set_num_threads(1)
    data = torch.load(args.prior, map_location="cpu", weights_only=True)
    net = nets.from_arch(data["arch"]).eval()
    net.load_state_dict(data["weights"])
    grid = scene.Grid(**data["grid"])
    scores, returns = [], []
    for folder in args.episodes:
        x, actions, progress = rollout(folder, grid)
        with torch.no_grad():
            h = torch.cat([net.encode(*(v[i:i+128] for v in x)) for i in range(0, len(actions), 128)])
        logp = torch.log_softmax(net.mode_head(h), -1)
        scores.append(logp.gather(1, actions[:, None]).sum())
        returns.append(progress)
        print(folder.name, "actions", actions.bincount(minlength=net.k).tolist(), "progress m", progress)
    rewards = torch.tensor(returns)
    advantage = rewards - (rewards.sum()-rewards)/(len(scores)-1)
    if not advantage.any():
        raise SystemExit("Equal returns, no update")
    loss = -(torch.stack(scores)*advantage).mean()
    opt = torch.optim.Adam(net.mode_head.parameters(), lr=args.lr)
    loss.backward()
    opt.step()
    torch.save({**data, "weights": net.state_dict()}, args.out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prior", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--lr", type=float, default=1e-3)
    parser.add_argument("episodes", type=Path, nargs="+", help="same initial world and prior, independent exploration seeds")
    args = parser.parse_args()
    if len(args.episodes) < 2:
        parser.error("A leave-one-out baseline needs at least two runs")
    update(args)
