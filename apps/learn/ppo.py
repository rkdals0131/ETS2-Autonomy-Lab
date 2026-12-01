"""PPO with invalid-action masking over the simulator's worker processes (single file, in the
style of CleanRL's ppo.py; no RL framework).

    python ppo.py --init runs/bc/bc.pt --minutes 4 --actions lane --run ppo_bc
    python ppo.py --init scratch --minutes 4 --actions lane --run ppo_scratch
    python ppo.py --init runs/bc/bc.pt --decisions 2000000 --workers 8 --run long   # the long run

Masking: the logits of masked actions are set to contract.MASKED_LOGIT before the softmax, so a
masked action has probability 0 and is never sampled; the mask stored with each sample is used
again in the update. A truncated episode (time limit, road end) is bootstrapped from the value
of its last observation; a terminated one (collision, off the road) is not.

Learning rate: linear decay from --lr to --lr x --lr-final over the run (its length is --minutes
or --decisions, whichever is reached first). Evaluation during the run: every --eval-every
updates, the current policy (argmax) drives --eval-seeds fixed seeds per --eval-scenarios for
--eval-s seconds in the learner process (no extra worker), logged to eval.csv.

Logs under runs/<run>/: progress.csv (one row per update), episodes.csv (every finished
episode), eval.csv, args.json, checkpoints every --save-every updates and final.pt. Checkpoints
record the action set (--actions all or lane: 3-6 always masked). --device auto (default: the GPU
when CUDA works, else the CPU; devices.py), cuda or cpu: the network, the rollout buffers and the
update; the simulators stay in their CPU worker processes.
"""
import argparse
import csv
import json
import pathlib
import time

import numpy as np
import torch
import torch.nn.functional as F

import contract as C
import devices as D
import model as M
from vecenv import VecEnv


def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", default="ppo")
    ap.add_argument("--init", default="scratch", help="scratch, or a checkpoint (bc.py's or ppo.py's; its structure)")
    ap.add_argument("--structure", default="slots", choices=M.STRUCTURES, help="network from scratch (model.py)")
    ap.add_argument("--size", default="", choices=("",) + M.SIZES, help="its preset size; default the structure's defaults")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--steps", type=int, default=128, help="decisions per worker per rollout")
    ap.add_argument("--decisions", type=int, default=10**9, help="stop after this many decisions")
    ap.add_argument("--minutes", type=float, default=0, help="stop after this much wall time (0: no limit)")
    ap.add_argument("--scenarios", default="0,1,2,4")
    ap.add_argument("--episode-s", type=float, default=300)
    ap.add_argument("--randomize", action="store_true", help="domain randomization on (scenario field randomize=1)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--actions", default="lane", choices=C.ACTION_SETS, help="action set (contract C2)")
    ap.add_argument("--lr", type=float, default=3e-4)
    ap.add_argument("--lr-final", type=float, default=0.1, help="the last learning rate as a share of --lr")
    ap.add_argument("--eval-every", type=int, default=15, help="updates between evaluations (0: none)")
    ap.add_argument("--eval-scenarios", default="0,1,4")
    ap.add_argument("--eval-seeds", type=int, default=1)
    ap.add_argument("--eval-s", type=float, default=90)
    ap.add_argument("--gamma", type=float, default=0.99)
    ap.add_argument("--lam", type=float, default=0.95)
    ap.add_argument("--epochs", type=int, default=4)
    ap.add_argument("--minibatches", type=int, default=4)
    ap.add_argument("--clip", type=float, default=0.2)
    ap.add_argument("--ent", type=float, default=0.01)
    ap.add_argument("--vf", type=float, default=0.5)
    ap.add_argument("--max-grad-norm", type=float, default=0.5)
    ap.add_argument("--reward-scale", type=float, default=0.1, help="rewards x this for the value and advantages")
    ap.add_argument("--save-every", type=int, default=20)
    ap.add_argument("--threads", type=int, default=2, help="torch threads in the learner")
    D.add_argument(ap)
    ap.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
    ap.add_argument("--runs", default="runs")
    return ap.parse_args()


def evaluate_now(net, args, ets2sim):
    """The current policy (argmax) on fixed seeds; returns one row of means."""
    dev = D.of(net)
    rows = []
    for scenario in (int(s) for s in args.eval_scenarios.split(",")):
        for k in range(args.eval_seeds):
            env = ets2sim.Ets2SimEnv(policy="external", scenario=scenario, action_set=args.actions, episode_s=args.eval_s)
            obs, info = env.reset(seed=9000 + k)
            total, done = 0.0, False
            changes_wanted = 0
            while not done:
                with torch.no_grad():
                    logits = net.logits(torch.from_numpy(obs[None]).to(dev),
                                        torch.from_numpy(info["action_mask"][None].astype(np.float32)).to(dev))[0]
                action = int(logits.argmax())
                changes_wanted += action in (C.CHANGE_LEFT, C.CHANGE_RIGHT)
                obs, reward, term, trunc, info = env.step(action)
                total += reward
                done = term or trunc
            m = info["metrics"]
            rows.append({"return": total, "kmh": m["mean_speed_mps"] * 3.6, "lane_changes": m["lane_changes_started"],
                         "out_of_right_pct": 100 * m["out_of_right_s"] / max(1e-9, m["time_s"]),
                         "keep_right_s": m["keep_right_s"], "signal_idle_s": m["signal_idle_s"],
                         "wish_share": changes_wanted / max(1, m["decisions"]), "failed": int(term)})
            env.close()
    out = {k: round(float(np.mean([r[k] for r in rows])), 3) for k in rows[0]}
    out["failed"] = sum(r["failed"] for r in rows)
    return out


def main():
    args = parse()
    torch.manual_seed(args.seed)
    torch.set_num_threads(args.threads)
    out = pathlib.Path(args.runs) / args.run
    out.mkdir(parents=True, exist_ok=True)
    (out / "args.json").write_text(json.dumps(vars(args), indent=1))
    if args.init == "scratch":
        net = M.build(args.structure, args.size or None)
    else:
        net, data = M.load(args.init)
        if data["action_set"] != args.actions:
            print(f"note: {args.init} was trained with actions={data['action_set']}, this run uses {args.actions}")
    device = D.pick(args.device)
    net.to(device)
    print(f"{M.parameter_count(net)} parameters ({M.arch_of(net)['structure']}), init {args.init}, actions {args.actions}, "
          f"device {D.describe(device)}")
    opt = torch.optim.Adam(net.parameters(), lr=args.lr, eps=1e-5)
    from vecenv import import_sim
    ets2sim = import_sim()
    eval_f = open(out / "eval.csv", "w", newline="")
    eval_log = None
    W, T = args.workers, args.steps
    scenarios = [int(s) for s in args.scenarios.split(",")]
    overrides = {"episode_s": args.episode_s}
    if args.randomize:
        overrides["randomize"] = 1
    obs_b = torch.zeros(T, W, C.OBS_SIZE, device=device)
    mask_b = torch.zeros(T, W, C.ACTION_COUNT, device=device)
    act_b = torch.zeros(T, W, dtype=torch.long, device=device)
    logp_b = torch.zeros(T, W, device=device)
    rew_b = torch.zeros(T, W, device=device)
    done_b = torch.zeros(T, W, device=device)
    val_b = torch.zeros(T, W, device=device)
    progress = open(out / "progress.csv", "w", newline="")
    plog = None
    episodes_f = open(out / "episodes.csv", "w", newline="")
    elog = None
    recent = []
    decisions, update = 0, 0
    start = time.perf_counter()
    with VecEnv(workers=W, policy="external", scenarios=scenarios, seed=args.seed, priority=args.priority,
                action_set=args.actions, **overrides) as env:
        o, m = env.reset()
        obs = torch.from_numpy(o).to(device)
        mask = torch.from_numpy(m.astype(np.float32)).to(device)
        while decisions < args.decisions and (args.minutes <= 0 or time.perf_counter() - start < args.minutes * 60):
            update += 1
            # Linear learning-rate decay over the run's length (time or decisions).
            done_share = decisions / args.decisions if args.decisions < 10**9 else 0.0
            if args.minutes > 0:
                done_share = max(done_share, (time.perf_counter() - start) / (args.minutes * 60))
            lr = args.lr * (1 - (1 - args.lr_final) * min(1.0, done_share))
            for group in opt.param_groups:
                group["lr"] = lr
            t_rollout = time.perf_counter()
            finished = []
            raw_reward = 0.0   # the simulator's reward (no scale, no bootstrap), for the log
            for t in range(T):
                with torch.no_grad():
                    logits, value = net(obs, mask)
                    dist = torch.distributions.Categorical(logits=logits)
                    action = dist.sample()
                obs_b[t], mask_b[t], act_b[t], logp_b[t], val_b[t] = obs, mask, action, dist.log_prob(action), value
                o, m, r, term, trunc, infos = env.step(action.cpu().numpy())
                raw_reward += float(r.sum())
                r = torch.from_numpy(r) * args.reward_scale
                for w, info in enumerate(infos):
                    if "episode" in info:
                        ep = info["episode"]
                        finished.append(ep)
                        if trunc[w] and not term[w]:   # bootstrap the time limit
                            with torch.no_grad():
                                _, v_last = net(torch.from_numpy(info["final_obs"][None]).to(device))
                            r[w] += args.gamma * float(v_last[0])
                rew_b[t] = r.to(device)
                done_b[t] = torch.from_numpy((term | trunc).astype(np.float32)).to(device)
                obs = torch.from_numpy(o).to(device)
                mask = torch.from_numpy(m.astype(np.float32)).to(device)
            decisions += T * W
            rollout_s = time.perf_counter() - t_rollout
            # GAE.
            with torch.no_grad():
                _, next_value = net(obs, mask)
            adv = torch.zeros(T, W, device=device)
            last = torch.zeros(W, device=device)
            for t in reversed(range(T)):
                nv = next_value if t == T - 1 else val_b[t + 1]
                nonterminal = 1.0 - done_b[t]
                delta = rew_b[t] + args.gamma * nv * nonterminal - val_b[t]
                last = delta + args.gamma * args.lam * nonterminal * last
                adv[t] = last
            ret = adv + val_b
            # Update.
            t_update = time.perf_counter()
            b_obs, b_mask, b_act = obs_b.reshape(-1, C.OBS_SIZE), mask_b.reshape(-1, C.ACTION_COUNT), act_b.reshape(-1)
            b_logp, b_adv, b_ret, b_val = logp_b.reshape(-1), adv.reshape(-1), ret.reshape(-1), val_b.reshape(-1)
            n = b_act.shape[0]
            mb = max(1, n // args.minibatches)
            stats = {"pg_loss": 0.0, "v_loss": 0.0, "entropy": 0.0, "approx_kl": 0.0, "clipfrac": 0.0}
            count = 0
            for _ in range(args.epochs):
                perm = torch.randperm(n).to(device)   # the CPU generator on every device
                for i in range(0, n, mb):
                    idx = perm[i:i + mb]
                    logits, value = net(b_obs[idx], b_mask[idx])
                    dist = torch.distributions.Categorical(logits=logits)
                    logp = dist.log_prob(b_act[idx])
                    ratio = (logp - b_logp[idx]).exp()
                    a = b_adv[idx]
                    a = (a - a.mean()) / (a.std() + 1e-8)
                    pg = torch.max(-a * ratio, -a * ratio.clamp(1 - args.clip, 1 + args.clip)).mean()
                    v_clipped = b_val[idx] + (value - b_val[idx]).clamp(-args.clip, args.clip)
                    v_loss = 0.5 * torch.max((value - b_ret[idx]) ** 2, (v_clipped - b_ret[idx]) ** 2).mean()
                    # Entropy over the allowed actions only (masked ones have probability 0; their
                    # terms are left out rather than 0 * log 0, whose gradient is NaN).
                    plogp = dist.probs * dist.logits
                    entropy = -torch.where(b_mask[idx] > 0.5, plogp, torch.zeros_like(plogp)).sum(1).mean()
                    loss = pg + args.vf * v_loss - args.ent * entropy
                    opt.zero_grad()
                    loss.backward()
                    torch.nn.utils.clip_grad_norm_(net.parameters(), args.max_grad_norm)
                    opt.step()
                    with torch.no_grad():
                        stats["pg_loss"] += float(pg)
                        stats["v_loss"] += float(v_loss)
                        stats["entropy"] += float(entropy)
                        stats["approx_kl"] += float(((ratio - 1) - (logp - b_logp[idx])).mean())
                        stats["clipfrac"] += float(((ratio - 1).abs() > args.clip).float().mean())
                    count += 1
            update_s = time.perf_counter() - t_update
            for k in stats:
                stats[k] /= max(1, count)
            recent = (recent + finished)[-20:]
            hist = np.bincount(b_act.cpu().numpy(), minlength=C.ACTION_COUNT) / n
            wall = time.perf_counter() - start
            row = {"update": update, "decisions": decisions, "wall_s": round(wall, 1), "lr": f"{lr:.2e}",
                   "decisions_per_s": round(T * W / (rollout_s + update_s), 1), "rollout_s": round(rollout_s, 2),
                   "update_s": round(update_s, 3), "reward_per_decision": round(raw_reward / (T * W), 4),
                   "episodes_finished": len(finished),
                   "episode_return_mean20": round(float(np.mean([e["return"] for e in recent])), 2) if recent else "",
                   "episode_reward_per_decision_mean20": round(float(np.mean([e["return"] / e["length"] for e in recent])), 4) if recent else "",
                   **{k: round(v, 5) for k, v in stats.items()},
                   **{f"p_{a}": round(float(h), 3) for a, h in zip(C.ACTIONS, hist)}}
            if plog is None:
                plog = csv.DictWriter(progress, fieldnames=list(row.keys()))
                plog.writeheader()
            plog.writerow(row)
            progress.flush()
            for ep in finished:
                e = {"update": update, **ep}
                if elog is None:
                    elog = csv.DictWriter(episodes_f, fieldnames=list(e.keys()))
                    elog.writeheader()
                elog.writerow(e)
            episodes_f.flush()
            print(f"update {update} decisions {decisions} wall {wall:.0f}s rollout {rollout_s:.1f}s update {update_s:.2f}s "
                  f"reward/decision {row['reward_per_decision']:.3f} episodes {len(finished)} return20 {row['episode_return_mean20']} "
                  f"entropy {stats['entropy']:.3f} kl {stats['approx_kl']:.4f} "
                  + " ".join(f"{a}={h:.2f}" for a, h in zip(C.ACTIONS, hist) if h > 0.005), flush=True)
            if update % args.save_every == 0:
                M.save(out / f"update_{update:05d}.pt", net, action_set=args.actions, kind="ppo", update=update, decisions=decisions)
            if args.eval_every and update % args.eval_every == 0:
                t_eval = time.perf_counter()
                result = {"update": update, "decisions": decisions, "wall_s": round(wall, 1), **evaluate_now(net, args, ets2sim)}
                result["eval_s"] = round(time.perf_counter() - t_eval, 1)
                if eval_log is None:
                    eval_log = csv.DictWriter(eval_f, fieldnames=list(result.keys()))
                    eval_log.writeheader()
                eval_log.writerow(result)
                eval_f.flush()
                print("eval", result, flush=True)
    M.save(out / "final.pt", net, action_set=args.actions, kind="ppo", update=update, decisions=decisions)
    progress.close()
    episodes_f.close()
    eval_f.close()
    print("saved", out / "final.pt")


if __name__ == "__main__":
    main()
