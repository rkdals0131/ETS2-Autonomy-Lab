"""Environment throughput: decisions per second over worker processes (random masked actions).

    python bench.py --workers 1,2,4 --seconds 40
"""
import argparse
import time

import numpy as np

from vecenv import VecEnv


def measure(workers, seconds, scenarios, episode_s, priority):
    rng = np.random.default_rng(0)
    with VecEnv(workers=workers, scenarios=scenarios, seed=100, episode_s=episode_s, priority=priority) as env:
        obs, mask = env.reset()
        for _ in range(3):  # warm up (process start, first resets)
            actions = [rng.choice(np.flatnonzero(m)) for m in mask]
            obs, mask, *_ = env.step(actions)
        steps, start = 0, time.perf_counter()
        while time.perf_counter() - start < seconds:
            actions = [rng.choice(np.flatnonzero(m)) for m in mask]
            obs, mask, *_ = env.step(actions)
            steps += workers
        wall = time.perf_counter() - start
    return steps / wall


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", default="1,2,4")
    ap.add_argument("--seconds", type=float, default=40)
    ap.add_argument("--scenarios", default="0,1,2,4")
    ap.add_argument("--episode-s", type=float, default=300)
    ap.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
    args = ap.parse_args()
    scenarios = [int(s) for s in args.scenarios.split(",")]
    print("| workers | decisions/s | per worker |")
    print("|---|---|---|")
    for w in [int(x) for x in args.workers.split(",")]:
        rate = measure(w, args.seconds, scenarios, args.episode_s, args.priority)
        print(f"| {w} | {rate:.0f} | {rate / w:.0f} |", flush=True)


if __name__ == "__main__":
    main()
