"""Pack frozen grid and DAgger supervision. Only missing indices are padding."""
import argparse
from pathlib import Path
import time

import numpy as np
import torch

from .v3 import physics, rollout
from .v3_obs import SHAPES

CACHE = Path("runs/v3-road-v2")
ROOT = Path("runs/v3-road-v3")


def safety_legal(y):
    """Allow only the small continuous speed penalty. Works on tensors and NumPy labels."""
    return ~((y[..., :3] < 1.).any(-1) | (y[..., 3] < .90))


def decision_metrics(safety, scores, choice):
    strict = (safety >= 1.).all(-1)
    safe = safety_legal(safety)
    best = scores.argmax()
    return dict(strict_legal=bool(strict[choice]), teacher_strict_legal=bool(strict[best]),
                safety_legal=bool(safe[choice]), teacher_safety_legal=bool(safe[best]),
                strict_available=bool(strict.any()), safety_available=bool(safe.any()),
                teacher_regret=float(scores[best]-scores[choice]))


def summarize_decisions(rows):
    regrets = [row["teacher_regret"] for row in rows]
    counts = {k: sum(row[k] for row in rows) for k in rows[0] if k != "teacher_regret"}
    return dict(n=len(rows), **counts, mean_regret=float(np.mean(regrets)),
                p95_regret=float(np.percentile(regrets, 95)))


def pack(src):
    with np.load(src) as f:
        data = dict(f)
    return pack_arrays(data)


def pack_arrays(data):
    obs = {k: data[k] for k in SHAPES}
    start = data["offsets"][:-1, None]
    targets = np.column_stack((data["anchor_best"], data["winner"]))
    valid = targets >= 0
    # A zero-score fallback has no feasible imitation target.
    valid[:, -1] &= data["total_score"][data["winner"]+start[:, 0]] > 0
    best = targets.clip(min=0)+start
    # The selected anchor supervises the global winner, as well as its own per-mode optimum.
    obs["target"] = np.concatenate((data["paths"][best, 4::5, :4], data["controls"][best, 4::5, 1:2]), -1)
    obs["target_mask"] = valid
    obs["winner_mode"] = data["mode"][best[:, -1]].astype(np.int64)
    idx = data["diverse"].reshape(len(best), -1)
    if "student" in data:
        idx = np.column_stack((idx, data["student"]))
    obs["present"] = idx >= 0
    ids = idx.clip(min=0)+start
    labels = np.column_stack((data["safety"], data["quality"], data["total_score"]))
    obs["labels"] = labels[ids]
    return obs, data["paths"][ids], data["controls"][ids]


class FeatureCache:
    """Static offline physics only. Reuse the same function as the live scorer."""
    def __init__(self, count, batch=8, traffic=False):
        self.batch = batch
        self.o = {k: torch.zeros(self.batch, *shape, device="cuda") for k, shape in SHAPES.items()}
        self.p = torch.zeros(self.batch, count, 80, 4, device="cuda")
        self.u = torch.zeros(self.batch, count, 80, 2, device="cuda")
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(2):
                physics(self.o, self.p, self.u)
        stream.synchronize()
        self.graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(self.graph, stream=stream):
            if traffic:
                full = torch.cat((self.p, rollout(self.o, self.u)[0][..., 4:]), -1)
                self.short = full[:, :, 4::5].contiguous()
                self.features = physics(self.o, full, self.u)
            else:
                self.features = physics(self.o, self.p, self.u)

    def __call__(self, data, paths, controls):
        out, short = [], []
        for i in range(0, len(paths), self.batch):
            rows = slice(i, i+self.batch)
            n = len(paths[rows])
            for k in self.o:
                src = torch.from_numpy(data[k][rows])
                if k == "corridor_meta" and src.size(-1) == 5:
                    src = torch.nn.functional.pad(src, (0, 2))
                    src[:, -1] = -1
                self.o[k][:n].copy_(src, non_blocking=True)
            self.p[:n].copy_(torch.from_numpy(paths[rows]), non_blocking=True)
            self.u[:n].copy_(torch.from_numpy(controls[rows]), non_blocking=True)
            self.graph.replay()
            out.append(self.features[:n].clone())
            if hasattr(self, "short"):
                short.append(self.short[:n].clone())
        if short:
            data["short"] = torch.cat(short).cpu().numpy()
        return torch.cat(out).cpu().numpy()


@torch.inference_mode()
def prepare(source, dest):
    dest.mkdir(parents=True, exist_ok=True)
    cache = None
    count = 0
    t0 = time.perf_counter()
    for src in sorted(source.glob("*/grid-*.npz")):
        path = dest/(src.parent.name+"-"+src.name)
        if path.exists():
            continue
        obs, paths, controls = pack(src)
        if cache is None:
            cache = FeatureCache(paths.shape[1])
        obs["features"] = cache(obs, paths, controls)
        if not np.isfinite(obs["features"]).all():
            raise ArithmeticError(f"nonfinite physics: {src}")
        obs["paths"] = paths
        obs["request"] = controls[..., 1]
        with path.with_suffix(".tmp").open("wb") as f:
            np.savez(f, **obs)
        path.with_suffix(".tmp").replace(path)
        count += len(paths)
        if count % 4096 < len(paths):
            print("scenes", count, "seconds", round(time.perf_counter()-t0, 1))
    print(dest, "new scenes", count, "seconds", round(time.perf_counter()-t0, 1),
          "peak MiB", torch.cuda.max_memory_reserved()/2**20)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    prepare(args.source, args.dest)
