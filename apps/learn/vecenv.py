"""Simulators in worker processes (one simulator each, its own seeds), stepped together.

    env = VecEnv(workers=4, policy="external", scenarios=(0, 1, 2, 4), seed=1, action_set="lane", episode_s=300)
    obs, mask = env.reset()                    # [W, 118] float32, [W, 7] bool
    obs, mask, reward, terminated, truncated, infos = env.step(actions)

A finished episode resets itself in the worker: the returned obs and mask are the new episode's,
and that worker's info holds "episode" (return, length, metrics, scenario, seed) and "final_obs"
(the last observation, for bootstrapping a truncated episode). Every info holds
"teacher_action" (Sim::teacher_action) of the step just taken. idm_mobil_actions() asks every
worker what the IDM+MOBIL baseline would do at its current observation (bc.py's labels).
action_set "lane" masks actions 3-6 in every worker (contract C2).

Seeds: worker w's k-th episode uses seed + 1_000_003 * w + k, and its scenario is drawn from
scenarios by a generator seeded from (seed, w). Workers run at below-normal priority by default
(the game keeps its frame rate); priority="normal" turns that off.
"""
import ctypes
import multiprocessing as mp
import os
import pathlib
import sys

import numpy as np

import contract as C

SIM_PYTHON = pathlib.Path(__file__).resolve().parents[1] / "sim" / "python"


def import_sim():
    if str(SIM_PYTHON) not in sys.path:
        sys.path.insert(0, str(SIM_PYTHON))
    import ets2sim
    return ets2sim


def lower_priority():
    """This process at below-normal priority (Windows); elsewhere nice +5."""
    try:
        if os.name == "nt":
            k32 = ctypes.windll.kernel32
            k32.SetPriorityClass(k32.GetCurrentProcess(), 0x00004000)  # BELOW_NORMAL_PRIORITY_CLASS
        else:
            os.nice(5)
    except Exception:
        pass


class _Episodes:
    """One worker's simulator and its episode schedule."""

    def __init__(self, index, policy, scenarios, seed, overrides, action_set="all"):
        ets2sim = import_sim()
        self.env = ets2sim.Ets2SimEnv(policy=policy, scenario=scenarios[0], action_set=action_set, **overrides)
        self.index, self.scenarios, self.seed = index, list(scenarios), int(seed)
        self.rng = np.random.default_rng([int(seed), index])
        self.count = 0
        self.ret = 0.0
        self.length = 0

    def reset(self):
        scenario = int(self.scenarios[self.rng.integers(len(self.scenarios))])
        self.episode_seed = self.seed + 1_000_003 * self.index + self.count
        self.scenario = scenario
        self.count += 1
        self.ret, self.length = 0.0, 0
        obs, info = self.env.reset(seed=self.episode_seed, options={"scenario": scenario})
        return obs, info["action_mask"]

    def step(self, action):
        obs, reward, terminated, truncated, info = self.env.step(int(action))
        self.ret += reward
        self.length += 1
        out = {"teacher_action": info["teacher_action"]}
        if terminated or truncated:
            out["episode"] = {"return": self.ret, "length": self.length, "scenario": self.scenario,
                              "seed": self.episode_seed, "terminated": bool(terminated), **info["metrics"]}
            out["final_obs"] = obs
            obs, mask = self.reset()
        else:
            mask = info["action_mask"]
        return obs, mask, reward, terminated, truncated, out


def _worker(remote, index, policy, scenarios, seed, overrides, priority, action_set):
    if priority != "normal":
        lower_priority()
    episodes = _Episodes(index, policy, scenarios, seed, overrides, action_set)
    try:
        while True:
            command, data = remote.recv()
            if command == "step":
                remote.send(episodes.step(data))
            elif command == "reset":
                remote.send(episodes.reset())
            elif command == "idm_mobil":
                remote.send(episodes.env.idm_mobil_action())
            elif command == "close":
                break
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        episodes.env.close()
        remote.close()


class VecEnv:
    def __init__(self, workers=4, policy="external", scenarios=(0,), seed=1, priority="below_normal", action_set="all", **overrides):
        if workers < 1:
            raise ValueError("workers must be at least 1")
        ctx = mp.get_context("spawn")
        self.num = workers
        self.remotes, self.processes = [], []
        for w in range(workers):
            local, remote = ctx.Pipe()
            p = ctx.Process(target=_worker, args=(remote, w, policy, tuple(scenarios), seed, overrides, priority, action_set),
                            daemon=True)
            p.start()
            remote.close()
            self.remotes.append(local)
            self.processes.append(p)

    def reset(self):
        for r in self.remotes:
            r.send(("reset", None))
        results = [r.recv() for r in self.remotes]
        return np.stack([o for o, _ in results]), np.stack([m for _, m in results])

    def step(self, actions):
        for r, a in zip(self.remotes, actions):
            r.send(("step", int(a)))
        results = [r.recv() for r in self.remotes]
        obs, mask, reward, terminated, truncated, infos = zip(*results)
        return (np.stack(obs), np.stack(mask), np.asarray(reward, dtype=np.float32),
                np.asarray(terminated), np.asarray(truncated), list(infos))

    def idm_mobil_actions(self):
        """What IDM+MOBIL would do now in each worker (Sim::idm_mobil_action)."""
        for r in self.remotes:
            r.send(("idm_mobil", None))
        return np.array([r.recv() for r in self.remotes])

    def close(self):
        for r in self.remotes:
            try:
                r.send(("close", None))
            except (BrokenPipeError, OSError):
                pass
        for p in self.processes:
            p.join(timeout=10)
            if p.is_alive():
                p.terminate()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def sample_masked(logits, rng=None):
    """A sample from softmax(logits) per row (logits already masked); numpy, for tools."""
    rng = rng or np.random.default_rng()
    z = logits - logits.max(axis=1, keepdims=True)
    p = np.exp(z)
    p /= p.sum(axis=1, keepdims=True)
    return np.array([rng.choice(C.ACTION_COUNT, p=row) for row in p])
