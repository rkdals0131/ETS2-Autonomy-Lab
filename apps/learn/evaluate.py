"""Evaluation: N seeds over the simulator's scenarios for the baselines and checkpoints.

    python evaluate.py --seeds 4 --scenarios 0,1,2,3,4 --minutes 5 --checkpoint runs/ppo/final.pt

Policies: tree (the repo's behavior tree), idm_mobil (IDM+MOBIL through the action interface),
keep (always keep), and each --checkpoint (argmax of the masked logits; --sample samples
instead). Seeds are 1000 + k for every policy, so all policies drive the same roads and traffic
starts. One episode per process job, --workers at a time.

Table per policy and scenario (means over seeds unless said): distance km, mean km/h, lane
changes started, time out of the rightmost lane %, minimum TTC s (the minimum over seeds),
episodes with a collision, episodes off the road, return (the simulator's reward sum).
"""
import argparse
import csv
import math
import multiprocessing as mp
import pathlib
import time

import numpy as np

from vecenv import import_sim, lower_priority


def run_episode(job):
    policy, label, scenario, seed, episode_s, sample, overrides, priority, action_set = job
    if priority != "normal":
        lower_priority()
    ets2sim = import_sim()
    net = None
    if policy.startswith("ckpt:"):
        import torch
        import model as M
        torch.set_num_threads(1)
        net, _ = M.load(policy[5:])
        net.eval()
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
            with torch.no_grad():
                logits = net.logits(torch.from_numpy(obs[None]), torch.from_numpy(info["action_mask"][None].astype(np.float32)))[0]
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
    ap.add_argument("--out", default="runs/eval/episodes.csv")
    args = ap.parse_args()
    policies = [(p, p) for p in args.policies.split(",") if p]
    for c in args.checkpoint:
        label, _, path = c.rpartition("=")
        policies.append(("ckpt:" + str(pathlib.Path(path).resolve()), label or pathlib.Path(path).stem))
    overrides = {"randomize": 1} if args.randomize else {}
    jobs = [(p, label, s, 1000 + k, args.minutes * 60, args.sample, overrides, args.priority, args.actions)
            for p, label in policies for s in (int(x) for x in args.scenarios.split(",")) for k in range(args.seeds)]
    start = time.perf_counter()
    with mp.get_context("spawn").Pool(args.workers) as pool:
        rows = pool.map(run_episode, jobs, chunksize=1)
    print(table(rows))
    print(f"\n{len(rows)} episodes in {time.perf_counter() - start:.0f} s")
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("episodes:", out)


if __name__ == "__main__":
    main()
