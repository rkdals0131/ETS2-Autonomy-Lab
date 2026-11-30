"""Behavior cloning from the behavior tree's teacher actions.

    python bc.py collect --decisions 20000 --workers 4 --out runs/bc/demos.npz
    python bc.py train --data runs/bc/demos.npz --out runs/bc/bc.pt

collect: the tree drives (policy behavior_tree); each decision stores the observation and mask
before the step and the step's teacher action (Sim::teacher_action: change left or right in the
step the tree first asks for one, keep otherwise). A label the mask forbids at that observation
(the tree asked later within the second, when the gap had opened) becomes keep; the count is
printed. The tree never changes speed or time gap, so only keep, change_left and change_right
occur.
train: cross entropy over the masked logits with class weights (changes are rare), a split by
episode for validation, then accuracy, per-class recall and precision, and the confusion matrix.
"""
import argparse
import json
import pathlib
import time

import numpy as np
import torch
import torch.nn.functional as F

import contract as C
import model as M
from vecenv import VecEnv


def collect(args):
    scenarios = [int(s) for s in args.scenarios.split(",")]
    obs_l, mask_l, act_l, raw_l, ep_l = [], [], [], [], []
    episode_id = np.arange(args.workers)
    next_id = args.workers
    episodes = []
    start = time.perf_counter()
    with VecEnv(workers=args.workers, policy="behavior_tree", scenarios=scenarios, seed=args.seed,
                episode_s=args.episode_s, priority=args.priority) as env:
        obs, mask = env.reset()
        while len(act_l) * args.workers < args.decisions:
            obs2, mask2, reward, term, trunc, infos = env.step(np.zeros(args.workers, dtype=int))
            raw = np.array([i["teacher_action"] for i in infos])
            label = np.where(mask[np.arange(args.workers), raw], raw, C.KEEP)
            obs_l.append(obs); mask_l.append(mask); act_l.append(label); raw_l.append(raw); ep_l.append(episode_id.copy())
            for w, info in enumerate(infos):
                if "episode" in info:
                    episodes.append(info["episode"])
                    episode_id[w] = next_id
                    next_id += 1
            obs, mask = obs2, mask2
    wall = time.perf_counter() - start
    data = dict(obs=np.concatenate(obs_l).astype(np.float32), mask=np.concatenate(mask_l).astype(bool),
                action=np.concatenate(act_l).astype(np.int64), raw_action=np.concatenate(raw_l).astype(np.int64),
                episode=np.concatenate(ep_l).astype(np.int64))
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, **data)
    n = len(data["action"])
    counts = np.bincount(data["action"], minlength=C.ACTION_COUNT)
    raw_counts = np.bincount(data["raw_action"], minlength=C.ACTION_COUNT)
    print(f"{n} decisions in {wall:.0f} s ({n / wall:.0f}/s, {args.workers} workers), {len(episodes)} finished episode(s)")
    print("labels:", {C.ACTIONS[a]: int(c) for a, c in enumerate(counts) if c},
          "| tree wishes:", {C.ACTIONS[a]: int(c) for a, c in enumerate(raw_counts) if c},
          f"| masked wishes relabelled keep: {int((data['raw_action'] != data['action']).sum())}")
    with open(out.with_suffix(".json"), "w") as f:
        json.dump({"decisions": n, "wall_s": wall, "episodes": episodes}, f, indent=1)


def report(net, obs, mask, action, title):
    with torch.no_grad():
        logits = net.logits(torch.from_numpy(obs), torch.from_numpy(mask.astype(np.float32)))
    pred = logits.argmax(1).numpy()
    acc = float((pred == action).mean())
    lines = [f"{title}: {len(action)} samples, accuracy {acc:.4f} (always keep: {float((action == C.KEEP).mean()):.4f})"]
    present = sorted(set(action.tolist()) | set(pred.tolist()))
    for a in present:
        tp = int(((pred == a) & (action == a)).sum())
        n_true, n_pred = int((action == a).sum()), int((pred == a).sum())
        recall = tp / n_true if n_true else float("nan")
        precision = tp / n_pred if n_pred else float("nan")
        lines.append(f"  {C.ACTIONS[a]:13s} true {n_true:6d} predicted {n_pred:6d} recall {recall:.3f} precision {precision:.3f}")
    conf = np.zeros((C.ACTION_COUNT, C.ACTION_COUNT), dtype=int)
    np.add.at(conf, (action, pred), 1)
    lines.append("  confusion (rows teacher, columns clone) over " + ", ".join(C.ACTIONS[a] for a in present) + ":")
    for a in present:
        lines.append("    " + " ".join(f"{conf[a, b]:6d}" for b in present))
    print("\n".join(lines))
    return acc


def train(args):
    torch.manual_seed(args.seed)
    torch.set_num_threads(args.threads)
    d = np.load(args.data)
    obs, mask, action, episode = d["obs"], d["mask"], d["action"], d["episode"]
    rng = np.random.default_rng(args.seed)
    eps = np.unique(episode)
    val_eps = set(rng.choice(eps, size=max(1, int(len(eps) * args.val_share)), replace=False).tolist())
    val = np.array([e in val_eps for e in episode])
    tr = ~val
    counts = np.bincount(action[tr], minlength=C.ACTION_COUNT).astype(np.float64)
    weights = np.where(counts > 0, np.clip(counts.sum() / (len(np.flatnonzero(counts)) * np.maximum(counts, 1)), 1, args.max_weight), 1)
    print("train samples", int(tr.sum()), "validation", int(val.sum()), "class weights",
          {C.ACTIONS[a]: round(float(w), 1) for a, w in enumerate(weights) if counts[a]})
    net = M.PolicyNet()
    opt = torch.optim.Adam(net.parameters(), lr=args.lr)
    o, m, a = torch.from_numpy(obs[tr]), torch.from_numpy(mask[tr].astype(np.float32)), torch.from_numpy(action[tr])
    w = torch.tensor(weights, dtype=torch.float32)
    start = time.perf_counter()
    for epoch in range(args.epochs):
        perm = torch.randperm(len(a))
        total = 0.0
        for i in range(0, len(a), args.batch):
            idx = perm[i:i + args.batch]
            loss = F.cross_entropy(net.logits(o[idx], m[idx]), a[idx], weight=w)
            opt.zero_grad()
            loss.backward()
            opt.step()
            total += float(loss.detach()) * len(idx)
        if epoch % max(1, args.epochs // 5) == 0 or epoch == args.epochs - 1:
            print(f"epoch {epoch + 1}/{args.epochs} loss {total / len(a):.4f}")
    print(f"trained in {time.perf_counter() - start:.0f} s, {M.parameter_count(net)} parameters")
    report(net, obs[tr], mask[tr], action[tr], "train")
    acc = report(net, obs[val], mask[val], action[val], "validation")
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    M.save(out, net, kind="bc", data=str(args.data), validation_accuracy=acc)
    print("saved", out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)
    c = sub.add_parser("collect")
    c.add_argument("--decisions", type=int, default=20000)
    c.add_argument("--workers", type=int, default=4)
    c.add_argument("--scenarios", default="0,1,2,4")
    c.add_argument("--episode-s", type=float, default=300)
    c.add_argument("--seed", type=int, default=1)
    c.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
    c.add_argument("--out", default="runs/bc/demos.npz")
    t = sub.add_parser("train")
    t.add_argument("--data", default="runs/bc/demos.npz")
    t.add_argument("--out", default="runs/bc/bc.pt")
    t.add_argument("--epochs", type=int, default=30)
    t.add_argument("--batch", type=int, default=256)
    t.add_argument("--lr", type=float, default=1e-3)
    t.add_argument("--max-weight", type=float, default=30)
    t.add_argument("--val-share", type=float, default=0.2)
    t.add_argument("--seed", type=int, default=1)
    t.add_argument("--threads", type=int, default=2)
    args = ap.parse_args()
    collect(args) if args.command == "collect" else train(args)


if __name__ == "__main__":
    main()
