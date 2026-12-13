"""Train and compare CPU PPO policies in fixed-route C7 counterfactual rollouts."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch import nn

from .waymax import ACCEL_MAX, ACCEL_MIN, STEP, STEPS, World, idm, read_episodes


ACTIONS = np.array([ACCEL_MIN, -2.0, -0.75, 0.0, 0.5, ACCEL_MAX])
GAMMA, GAE_LAMBDA = 0.99, 0.95


def observe(world):
    gap, lead = world.gap()
    limit = world.model.limit
    return np.array([world.v / 30.0, limit / 30.0, np.clip(gap, -5., 60.) / 60.,
                     np.clip(lead - world.v, -30., 30.) / 30., min(world.stop_gap(), 60.) / 60.,
                     (world.model.length - world.s) / 120., world.last_accel / 4., world.tick / STEPS],
                    dtype=np.float32)


class Policy(nn.Module):
    def __init__(self):
        super().__init__()
        self.encoder = nn.Sequential(nn.Linear(8, 48), nn.Tanh(), nn.Linear(48, 48), nn.Tanh())
        self.actor = nn.Linear(48, len(ACTIONS))
        self.critic = nn.Linear(48, 1)
        nn.init.orthogonal_(self.actor.weight, 0.01)
        nn.init.zeros_(self.actor.bias)

    def forward(self, x):
        h = self.encoder(x)
        return torch.distributions.Categorical(logits=self.actor(h)), self.critic(h).squeeze(-1)


@torch.no_grad()
def collect(net, models, traffic):
    worlds = [World(model, traffic) for model in models]
    active = np.arange(len(worlds))
    shape = (STEPS, len(worlds))
    obs = torch.zeros((*shape, 8))
    actions = torch.zeros(shape, dtype=torch.long)
    logp = torch.zeros(shape)
    values = torch.zeros(shape)
    rewards = torch.zeros(shape)
    valid = torch.zeros(shape, dtype=torch.bool)
    for t in range(STEPS):
        if not len(active):
            break
        states = torch.from_numpy(np.stack([observe(worlds[i]) for i in active]))
        dist, val = net(states)
        action = dist.sample()
        obs[t, active], actions[t, active] = states, action
        logp[t, active], values[t, active] = dist.log_prob(action), val
        valid[t, active] = True
        survivors = []
        for i, acceleration in zip(active, ACTIONS[action.numpy()]):
            reward, done = worlds[i].step(acceleration)
            rewards[t, i] = reward
            if not done:
                survivors.append(i)
        active = np.asarray(survivors, dtype=int)

    advantages = torch.zeros(shape)
    next_value = next_advantage = torch.zeros(len(worlds))
    for t in reversed(range(STEPS)):
        delta = rewards[t] + GAMMA * next_value - values[t]
        advantages[t] = valid[t] * (delta + GAMMA * GAE_LAMBDA * next_advantage)
        next_value, next_advantage = values[t], advantages[t]
    returns = values + advantages
    return (obs[valid], actions[valid], logp[valid], advantages[valid], returns[valid],
            float(rewards.sum(0).mean()))


def update(net, optimizer, batch):
    obs, actions, old_logp, advantages, returns, _ = batch
    advantages = (advantages - advantages.mean()) / (advantages.std(unbiased=False) + 1e-8)
    for _ in range(4):
        for j in torch.randperm(len(actions)).split(128):
            dist, values = net(obs[j])
            ratio = (dist.log_prob(actions[j]) - old_logp[j]).exp()
            actor = -torch.minimum(ratio * advantages[j], ratio.clamp(0.8, 1.2) * advantages[j]).mean()
            critic = (values - returns[j]).square().mean()
            loss = actor + 0.5 * critic - 0.01 * dist.entropy().mean()
            optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 0.5)
            optimizer.step()


def gap_policy(world):
    gap, lead = world.gap()
    stop = world.stop_gap()
    if stop < gap:
        gap, lead = stop - 1.0, 0.0
    target = world.model.limit if world.model.limit > 0 else 25.0
    return idm(world.v, gap, lead, target)


@torch.no_grad()
def evaluate(models, traffic, policy):
    rows = []
    for model in models:
        world = World(model, traffic)
        total = 0.0
        done = False
        while not done:
            reward, done = world.step(policy(world))
            total += reward
        rows.append({"time_s": model.time, "progress_m": float(world.s), "route_pct": float(100.0 * world.s / model.length),
                     "reward": float(total), "failure": world.failure, "episode_s": world.tick * STEP})
    count = Counter(row["failure"] for row in rows)
    summary = {"episodes": len(rows), **{key: float(np.mean([row[key] for row in rows]))
                                       for key in ("progress_m", "route_pct", "reward")},
               **{key: count[key] for key in ("collision", "red", "stop_sign")}}
    return summary, rows


def run(args):
    if args.train and args.train.resolve() == args.val.resolve():
        raise SystemExit("Train and validation must use separate recordings")
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    val = list(read_episodes(args.val, STEP * STEPS))
    if not val:
        raise SystemExit("The evaluation recording contains no forward routes")
    args.out.mkdir(parents=True, exist_ok=True)
    report = {"validation": args.val.parent.name, "validation_episodes": len(val), "results": {}}
    if args.train:
        train = list(read_episodes(args.train, STEP * STEPS))
        if not train:
            raise SystemExit("The training recording contains no forward routes")
        print(f"Train {len(train)} / validation {len(val)} scenes", flush=True)
        report.update(train=args.train.parent.name, train_episodes=len(train), updates=args.updates,
                      rollout_batch=args.batch, train_traffic=args.traffic)

    def record(name, policy):
        report["results"][name] = {}
        for traffic in ("replay", "idm"):
            summary, rows = evaluate(val, traffic, policy)
            report["results"][name][traffic] = summary
            (args.out / f"{name}-{traffic}.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
            print(name, traffic, summary, flush=True)

    record("coast", lambda world: 0.0)
    record("gap", gap_policy)

    def record_policy(name, net):
        net.eval()
        record(name, lambda world: ACTIONS[net(torch.from_numpy(observe(world)))[0].probs.argmax().item()])

    if args.evaluate:
        for checkpoint in args.evaluate:
            net = Policy()
            net.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))
            record_policy(f"{checkpoint.parent.name}-{checkpoint.stem}", net)
        (args.out / "summary.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        return

    for seed in args.seeds:
        torch.manual_seed(seed)
        rng = np.random.default_rng(seed)
        net = Policy()
        optimizer = torch.optim.Adam(net.parameters(), lr=3e-4)
        start = time.perf_counter()
        history = []
        transitions = 0
        for iteration in range(args.updates):
            chosen = rng.choice(len(train), size=min(args.batch, len(train)), replace=False)
            batch = collect(net, [train[i] for i in chosen], args.traffic)
            update(net, optimizer, batch)
            history.append(batch[-1])
            transitions += len(batch[0])
            if (iteration + 1) % 10 == 0:
                print(f"Seed {seed} update {iteration + 1} mean training reward {np.mean(history[-10:]):.3f}", flush=True)
        name = f"ppo-{seed}"
        print(f"{name} trained on {transitions} transitions in {time.perf_counter() - start:.1f} s", flush=True)
        torch.save(net.state_dict(), args.out / f"{name}.pt")
        record_policy(name, net)
        report["results"][name]["training"] = {"transitions": transitions, "mean_rollout_reward": history}
        (args.out / "summary.json").write_text(json.dumps(report, indent=2), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--train", type=Path)
    mode.add_argument("--evaluate", type=Path, nargs="+", metavar="CHECKPOINT",
                      help="evaluate frozen policies on --val with both replay and reactive traffic")
    parser.add_argument("--val", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--traffic", choices=("replay", "idm"), default="idm")
    parser.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    parser.add_argument("--updates", type=int, default=50)
    parser.add_argument("--batch", type=int, default=48)
    args = parser.parse_args()
    if args.updates < 1 or args.batch < 1:
        parser.error("--updates and --batch must be positive")
    run(args)
