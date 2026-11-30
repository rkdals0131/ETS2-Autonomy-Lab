"""Behavior cloning from the behavior tree, with IDM+MOBIL where the tree has no wish.

    python bc.py collect --decisions 60000 --workers 4 --actions lane --out runs/bc/demos.npz
    python bc.py train --data runs/bc/demos.npz --out runs/bc/bc.pt

collect: the tree drives (policy behavior_tree). Each decision stores the observation and mask
before the step and a label for it, with the sustained action meaning of contract C2 (docs/38):
- the tree's wish in the step (Sim::teacher_action: the side its ChangeLane wanted at the step's
  first planner tick that wanted one), including while its state machine is in Signal, WaitGap or
  Execute: this is the policy action that does what the tree did;
- where the tree wants nothing, what IDM+MOBIL would do at that observation (--mix-idm, on by
  default; asked before the step). The tree drives either way, so IDM+MOBIL's wishes label states
  but do not change the drive.
A label the mask forbids at that observation (the tree's wish came later in the second, when the
gap had opened) becomes keep; the counts are printed. The tree never changes speed or time gap,
so only keep, change_left and change_right occur.
The per-index minimum, maximum, mean and standard deviation of the observations are printed for
the ego and lead values and written to <out>.obs_stats.json (a check that the scales are sane).
train: cross entropy over the masked logits with class weights (changes are rarer than keep), a
split by episode for validation, cosine learning-rate decay, then accuracy, per-class recall and
precision, and the confusion matrix.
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


def obs_stats(obs):
    lo, hi, mean, std = obs.min(0), obs.max(0), obs.mean(0), obs.std(0)
    rows = []
    for i in range(C.OBS_SIZE):
        if i < C.OBS_VEHICLES_AT:
            name = C.OBS_NAMES[i]
        else:
            k = i - C.OBS_VEHICLES_AT
            lane, slot, value = k // (C.OBS_SLOTS_PER_LANE * C.OBS_SLOT), (k // C.OBS_SLOT) % C.OBS_SLOTS_PER_LANE, k % C.OBS_SLOT
            name = f"{('lane', 'left', 'right')[lane]}{'_ahead' if slot < 3 else '_behind'}{slot % 3}_" + \
                   ("valid", "rel_s", "rel_v", "length", "trailer")[value]
        rows.append({"index": i, "name": name, "min": round(float(lo[i]), 4), "max": round(float(hi[i]), 4),
                     "mean": round(float(mean[i]), 4), "std": round(float(std[i]), 4)})
    return rows


def print_stats(rows):
    print("observation scales (ego and lead; vehicle slots summarised):")
    for r in rows[:C.OBS_VEHICLES_AT]:
        print(f"  {r['index']:3d} {r['name']:20s} min {r['min']:8.3f} max {r['max']:8.3f} mean {r['mean']:8.3f} std {r['std']:7.3f}")
    slots = rows[C.OBS_VEHICLES_AT:]
    for v, label in enumerate(("valid", "rel_s", "rel_v", "length", "trailer")):
        vals = [r for r in slots if r["name"].endswith("_" + label)]
        print(f"  slots {label:8s} min {min(r['min'] for r in vals):8.3f} max {max(r['max'] for r in vals):8.3f}")
    wide = [r for r in rows if max(abs(r["min"]), abs(r["max"])) > 3]
    flat = [r["index"] for r in rows if r["std"] == 0]
    print(f"  values beyond +-3: {[(r['index'], r['name']) for r in wide] or 'none'}; constant indices: {flat}")


def collect(args):
    scenarios = [int(s) for s in args.scenarios.split(",")]
    obs_l, mask_l, act_l, tree_l, idm_l, ep_l = [], [], [], [], [], []
    episode_id = np.arange(args.workers)
    next_id = args.workers
    episodes = []
    start = time.perf_counter()
    with VecEnv(workers=args.workers, policy="behavior_tree", scenarios=scenarios, seed=args.seed, action_set=args.actions,
                episode_s=args.episode_s, priority=args.priority) as env:
        obs, mask = env.reset()
        while len(act_l) * args.workers < args.decisions:
            idm = env.idm_mobil_actions() if args.mix_idm else np.zeros(args.workers, dtype=int)
            obs2, mask2, reward, term, trunc, infos = env.step(np.zeros(args.workers, dtype=int))
            tree = np.array([i["teacher_action"] for i in infos])
            raw = np.where(tree != C.KEEP, tree, idm)
            label = np.where(mask[np.arange(args.workers), raw], raw, C.KEEP)
            obs_l.append(obs); mask_l.append(mask); act_l.append(label); tree_l.append(tree); idm_l.append(idm)
            ep_l.append(episode_id.copy())
            for w, info in enumerate(infos):
                if "episode" in info:
                    episodes.append(info["episode"])
                    episode_id[w] = next_id
                    next_id += 1
            obs, mask = obs2, mask2
    wall = time.perf_counter() - start
    data = dict(obs=np.concatenate(obs_l).astype(np.float32), mask=np.concatenate(mask_l).astype(bool),
                action=np.concatenate(act_l).astype(np.int64), tree_action=np.concatenate(tree_l).astype(np.int64),
                idm_action=np.concatenate(idm_l).astype(np.int64), episode=np.concatenate(ep_l).astype(np.int64))
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, **data)
    n = len(data["action"])
    tree, idm, action = data["tree_action"], data["idm_action"], data["action"]
    count = lambda a: {C.ACTIONS[k]: int(c) for k, c in enumerate(np.bincount(a, minlength=C.ACTION_COUNT)) if c}
    from_tree = tree != C.KEEP
    from_idm = (~from_tree) & (idm != C.KEEP)
    raw = np.where(from_tree, tree, idm)
    print(f"{n} decisions in {wall:.0f} s ({n / wall:.0f}/s, {args.workers} workers), {len(episodes)} finished episode(s)")
    print("labels:", count(action), "| tree wishes:", count(tree), "| IDM+MOBIL where the tree had none:", count(np.where(from_idm, idm, 0)))
    print(f"  labels from the tree {int((from_tree & (action == raw)).sum())}, from IDM+MOBIL {int((from_idm & (action == raw)).sum())}, "
          f"masked wishes relabelled keep {int((raw != action).sum())} (tree {int((from_tree & (raw != action)).sum())})")
    stats = obs_stats(data["obs"])
    print_stats(stats)
    with open(out.with_suffix(".json"), "w") as f:
        json.dump({"decisions": n, "wall_s": wall, "action_set": args.actions, "mix_idm": args.mix_idm,
                   "labels": count(action), "tree": count(tree), "episodes": episodes}, f, indent=1)
    with open(out.with_suffix(".obs_stats.json"), "w") as f:
        json.dump(stats, f, indent=1)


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
    mask = C.apply_action_set(mask, args.actions)
    action = np.where(mask[np.arange(len(action)), action], action, C.KEEP)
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
    steps = args.epochs * ((int(tr.sum()) + args.batch - 1) // args.batch)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=max(1, steps), eta_min=args.lr * 0.05)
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
            sched.step()
            total += float(loss.detach()) * len(idx)
        if epoch % max(1, args.epochs // 5) == 0 or epoch == args.epochs - 1:
            print(f"epoch {epoch + 1}/{args.epochs} loss {total / len(a):.4f} lr {sched.get_last_lr()[0]:.2e}")
    print(f"trained in {time.perf_counter() - start:.0f} s, {M.parameter_count(net)} parameters")
    report(net, obs[tr], mask[tr], action[tr], "train")
    acc = report(net, obs[val], mask[val], action[val], "validation")
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    M.save(out, net, action_set=args.actions, kind="bc", data=str(args.data), validation_accuracy=acc)
    print("saved", out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)
    c = sub.add_parser("collect")
    c.add_argument("--decisions", type=int, default=60000)
    c.add_argument("--workers", type=int, default=4)
    c.add_argument("--scenarios", default="0,1,2,4")
    c.add_argument("--episode-s", type=float, default=300)
    c.add_argument("--seed", type=int, default=1)
    c.add_argument("--actions", default="lane", choices=C.ACTION_SETS)
    c.add_argument("--mix-idm", default=True, action=argparse.BooleanOptionalAction,
                   help="IDM+MOBIL's wish where the tree has none (default on)")
    c.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
    c.add_argument("--out", default="runs/bc/demos.npz")
    t = sub.add_parser("train")
    t.add_argument("--data", default="runs/bc/demos.npz")
    t.add_argument("--out", default="runs/bc/bc.pt")
    t.add_argument("--actions", default="lane", choices=C.ACTION_SETS)
    t.add_argument("--epochs", type=int, default=30)
    t.add_argument("--batch", type=int, default=256)
    t.add_argument("--lr", type=float, default=1e-3)
    t.add_argument("--max-weight", type=float, default=10)
    t.add_argument("--val-share", type=float, default=0.2)
    t.add_argument("--seed", type=int, default=1)
    t.add_argument("--threads", type=int, default=2)
    args = ap.parse_args()
    collect(args) if args.command == "collect" else train(args)


if __name__ == "__main__":
    main()
