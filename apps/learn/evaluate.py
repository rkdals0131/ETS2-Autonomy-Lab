"""Evaluation: N seeds over the simulator's scenarios for the baselines and checkpoints.

    python evaluate.py --seeds 4 --scenarios 0,1,2,3,4 --minutes 5 --checkpoint runs/ppo/final.pt

Policies: tree (the repo's behavior tree), idm_mobil (IDM+MOBIL through the action interface),
keep (always keep), and each --checkpoint (argmax of the masked logits; --sample samples
instead). Seeds are 1000 + k for every policy, so all policies drive the same roads and traffic
starts. One episode per process job, --workers at a time.

Table per policy and scenario (means over seeds unless said): distance km, mean km/h, lane
changes started, time out of the rightmost lane %, minimum TTC s (the minimum over seeds),
episodes with a collision, episodes off the road, return (the simulator's reward sum).
--shadow adds each checkpoint in shadow mode on the same seeds (shadow_episode: the tree drives,
the checkpoint decides every decision and is compared with the tree's label): agreement, and
recall and precision of the tree's lane changes; rows in <out stem>_shadow.csv.
Checkpoints of any structure (model.py) load from their stored arch. Their inference is one
observation per call next to the simulator, on the CPU by default (--device cpu): measured
2026-12-01, a call on the GPU took 1.7-5 times longer than on one CPU thread for every structure
and size (launch and transfer per call; README); --device auto or cuda puts it on the GPU.
"""
import argparse
import csv
import math
import multiprocessing as mp
import pathlib
import time

import numpy as np

from vecenv import import_sim, lower_priority


def _load_net(path, device):
    """A checkpoint for one-observation-at-a-time inference on device (cpu by default; auto or
    cuda through devices.pick, auto falling back to the CPU)."""
    import torch
    import devices as D
    import model as M
    torch.set_num_threads(1)
    net, _ = M.load(path)
    return net.eval().to(D.pick(device))


def run_episode(job):
    policy, label, scenario, seed, episode_s, sample, overrides, priority, action_set, *rest = job
    device = rest[0] if rest else "cpu"
    if priority != "normal":
        lower_priority()
    ets2sim = import_sim()
    net = None
    if policy.startswith("ckpt:"):
        net = _load_net(policy[5:], device)
        sim_policy = "external"
    else:
        sim_policy = {"tree": "behavior_tree", "idm_mobil": "idm_mobil", "keep": "external"}[policy]
    env = ets2sim.Ets2SimEnv(policy=sim_policy, scenario=scenario, episode_s=episode_s, action_set=action_set, **overrides)
    obs, info = env.reset(seed=seed)
    rng = np.random.default_rng(seed)
    actions = np.zeros(7, dtype=np.int64)
    total, done = 0.0, False
    start = time.perf_counter()
    while not done:
        action = 0
        if net is not None:
            import torch
            dev = next(net.parameters()).device
            with torch.no_grad():
                logits = net.logits(torch.from_numpy(obs[None]).to(dev),
                                    torch.from_numpy(info["action_mask"][None].astype(np.float32)).to(dev))[0].cpu()
            if sample:
                p = torch.softmax(logits, 0).numpy().astype(np.float64)
                action = int(rng.choice(len(p), p=p / p.sum()))
            else:
                action = int(logits.argmax())
        obs, reward, terminated, truncated, info = env.step(action)
        actions[info["teacher_action"]] += 1
        total += reward
        done = terminated or truncated
    m = info["metrics"]
    env.close()
    return {"policy": label, "scenario": scenario, "seed": seed, "return": total, "terminated": int(terminated),
            "distance_km": m["distance_m"] / 1000, "mean_kmh": m["mean_speed_mps"] * 3.6, "time_s": m["time_s"],
            "lane_changes": m["lane_changes_started"], "out_of_right_pct": 100 * m["out_of_right_s"] / max(m["time_s"], 1e-9),
            "keep_right_s": m["keep_right_s"], "signal_idle_s": m["signal_idle_s"], "min_ttc_s": m["min_ttc_s"], "collision": int(m["collisions"] > 0),
            "offroad": int(m["offroad_frames"] > 0), "wall_s": time.perf_counter() - start,
            "actions": " ".join(str(int(a)) for a in actions)}


def shadow_episode(job):
    """The tree drives; a checkpoint decides at every decision, as the planner's shadow mode does
    in the game (docs/38), and is compared with the tree's label for that decision
    (Sim::teacher_action, the same rule as bc.py's labels: keep where the mask at the decision
    forbids the tree's side). Returns the 7x7 confusion (rows tree, columns checkpoint) and the
    share of decisions that agree."""
    path, label, scenario, seed, episode_s, overrides, priority, action_set, *rest = job
    if priority != "normal":
        lower_priority()
    import torch
    import contract as C
    net = _load_net(path, rest[0] if rest else "cpu")
    dev = next(net.parameters()).device
    ets2sim = import_sim()
    env = ets2sim.Ets2SimEnv(policy="behavior_tree", scenario=scenario, episode_s=episode_s, action_set=action_set, **overrides)
    obs, info = env.reset(seed=seed)
    confusion = np.zeros((C.ACTION_COUNT, C.ACTION_COUNT), dtype=np.int64)
    done = False
    start = time.perf_counter()
    while not done:
        mask = info["action_mask"]
        with torch.no_grad():
            pred = int(net.logits(torch.from_numpy(obs[None]).to(dev), torch.from_numpy(mask[None].astype(np.float32)).to(dev))[0].argmax())
        obs, _, terminated, truncated, info = env.step(0)
        tree = info["teacher_action"]
        confusion[tree if mask[tree] else C.KEEP, pred] += 1
        done = terminated or truncated
    env.close()
    total = int(confusion.sum())
    return {"policy": label, "scenario": scenario, "seed": seed, "decisions": total,
            "agree": float(np.trace(confusion)) / max(1, total), "wall_s": time.perf_counter() - start,
            "confusion": " ".join(str(int(v)) for v in confusion.ravel())}


def shadow_table(rows):
    """Per checkpoint: agreement and per-side recall and precision of the tree's lane changes."""
    lines = ["| policy | episodes | decisions | agree | keep recall | left recall | left precision | right recall | right precision |",
             "|---|---|---|---|---|---|---|---|---|"]
    for label in dict.fromkeys(r["policy"] for r in rows):
        conf = sum(np.array([int(v) for v in r["confusion"].split()]).reshape(7, 7) for r in rows if r["policy"] == label)
        rec = lambda a: f"{conf[a, a] / conf[a].sum():.3f}" if conf[a].sum() else "-"
        pre = lambda a: f"{conf[a, a] / conf[:, a].sum():.3f}" if conf[:, a].sum() else "-"
        n = int(conf.sum())
        lines.append(f"| {label} | {sum(r['policy'] == label for r in rows)} | {n} | {np.trace(conf) / max(1, n):.4f} | {rec(0)} | "
                     f"{rec(1)} | {pre(1)} | {rec(2)} | {pre(2)} |")
    return "\n".join(lines)


def table(rows):
    keys = sorted({(r["policy"], r["scenario"]) for r in rows}, key=lambda k: (k[1], k[0]))
    order = []
    for r in rows:
        if r["policy"] not in order:
            order.append(r["policy"])
    lines = ["| policy | scenario | seeds | distance km | mean km/h | lane changes | out of right % | keep-right charged s | signal idle s | min TTC s | collisions | off-road | return |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]

    def line(label, scenario, group):
        mean = lambda k: float(np.mean([g[k] for g in group]))
        ttc = min(g["min_ttc_s"] for g in group)
        return (f"| {label} | {scenario} | {len(group)} | {mean('distance_km'):.2f} | {mean('mean_kmh'):.1f} | {mean('lane_changes'):.1f} | "
                f"{mean('out_of_right_pct'):.0f} | {mean('keep_right_s'):.0f} | {mean('signal_idle_s'):.0f} | {'inf' if math.isinf(ttc) else f'{ttc:.1f}'} | {sum(g['collision'] for g in group)} | "
                f"{sum(g['offroad'] for g in group)} | {mean('return'):.1f} |")

    for scenario in sorted({k[1] for k in keys}):
        for label in order:
            group = [r for r in rows if r["policy"] == label and r["scenario"] == scenario]
            if group:
                lines.append(line(label, scenario, group))
    for label in order:
        lines.append(line(label, "all", [r for r in rows if r["policy"] == label]))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=4)
    ap.add_argument("--scenarios", default="0,1,2,3,4")
    ap.add_argument("--minutes", type=float, default=5)
    ap.add_argument("--policies", default="tree,idm_mobil,keep")
    ap.add_argument("--checkpoint", action="append", default=[], help="label=path or path; repeatable")
    ap.add_argument("--sample", action="store_true")
    ap.add_argument("--actions", default="lane", choices=["all", "lane"], help="action set for every policy (contract C2)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
    ap.add_argument("--randomize", action="store_true", help="domain randomization on (scenario field randomize=1)")
    ap.add_argument("--shadow", action="store_true", help="also each checkpoint in shadow mode: the tree drives, agreement with its labels")
    ap.add_argument("--out", default="runs/eval/episodes.csv")
    import devices as D
    D.add_argument(ap, default="cpu", help="checkpoint inference, one observation per call: cpu (default; faster than "
                                           "the GPU for every size, README), auto or cuda")
    args = ap.parse_args()
    policies = [(p, p) for p in args.policies.split(",") if p]
    for c in args.checkpoint:
        label, _, path = c.rpartition("=")
        policies.append(("ckpt:" + str(pathlib.Path(path).resolve()), label or pathlib.Path(path).stem))
    overrides = {"randomize": 1} if args.randomize else {}
    jobs = [(p, label, s, 1000 + k, args.minutes * 60, args.sample, overrides, args.priority, args.actions, args.device)
            for p, label in policies for s in (int(x) for x in args.scenarios.split(",")) for k in range(args.seeds)]
    shadow_jobs = [(p[5:], label, s, 1000 + k, args.minutes * 60, overrides, args.priority, args.actions, args.device)
                   for p, label in policies if p.startswith("ckpt:") and args.shadow
                   for s in (int(x) for x in args.scenarios.split(",")) for k in range(args.seeds)]
    start = time.perf_counter()
    with mp.get_context("spawn").Pool(args.workers) as pool:
        rows = pool.map(run_episode, jobs, chunksize=1)
        shadow = pool.map(shadow_episode, shadow_jobs, chunksize=1) if shadow_jobs else []
    print(table(rows))
    if shadow:
        print("\nshadow mode (the tree drives, the checkpoint decides):\n" + shadow_table(shadow))
    print(f"\n{len(rows) + len(shadow)} episodes in {time.perf_counter() - start:.0f} s")
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("episodes:", out)
    if shadow:
        with open(out.with_name(out.stem + "_shadow.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(shadow[0].keys()))
            w.writeheader()
            w.writerows(shadow)
        print("shadow episodes:", out.with_name(out.stem + "_shadow.csv"))


if __name__ == "__main__":
    main()
