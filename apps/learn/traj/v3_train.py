"""P0 only. Fit A+C on C7, choose by held-out recording loss. No simulator inputs."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import torch
import torch.nn.functional as F

from .v3 import Forecast
from .v3_obs import P0_SHAPES
from .v3_recordings import OUT, split


def load_data(paths, role, device):
    data = []
    for path in paths:
        if split(path.stem) != role:
            raise ValueError(f"{path} outside {role}")
        with np.load(path) as f:
            data.append({k: torch.from_numpy(f[k]) for k in (*P0_SHAPES, "truth", "valid", "condition", "behind")})
    return {k: torch.cat([row[k] for row in data]).to(device) for k in data[0]}


def loss_terms(future, logits, target, valid):
    """Winner by observed ADE. Gaussian likelihood over that trajectory and categorical CE per track."""
    delta = future[..., :2] - target[..., None, :, :2]
    dist = delta.detach().norm(dim=-1)
    winner = (dist * valid[..., None, :]).sum(-1).argmin(-1)
    std = future[..., 4:]
    logp = (.5 * (delta * (-std).exp()).square() + std).sum(-1)
    counts = valid.sum(-1)
    nll = (logp * valid[..., None, :]).sum(-1) / counts.clamp_min(1)[..., None]
    loss = (nll - logits.log_softmax(-1)).gather(-1, winner[..., None]).squeeze(-1)
    return (loss * (counts > 0)).sum(), (counts > 0).sum()


def batch_loss(net, data, ids):
    x = {k: v.index_select(0, ids) for k, v in data.items()}
    present = torch.ones((len(ids), 1), dtype=torch.bool, device=ids.device)
    if net.training:
        present = torch.rand(present.shape, device=ids.device) >= .30
    with torch.autocast("cuda", dtype=torch.bfloat16):
        pred, logits = net.forecast({k: x[k] for k in P0_SHAPES}, x["condition"][:, None], present)
    return loss_terms(pred[:, 0], logits[:, 0], x["truth"], x["valid"])


@torch.no_grad()
def validation(net, data):
    net.eval()
    indices = torch.arange(len(data["truth"]), device="cuda")
    losses, counts = zip(*(batch_loss(net, data, ids) for ids in indices.split(32)))
    return (sum(losses)/sum(counts).clamp_min(1)).item()


def fit(root, run, epochs):
    torch.manual_seed(0)
    paths = {r: sorted((root/r).glob("*.npz")) for r in ("train", "val")}
    train, val = (load_data(paths[r], r, "cuda") for r in paths)
    net = Forecast().cuda()
    opt = torch.optim.AdamW(net.parameters(), lr=3e-4, fused=True)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    n = len(train["truth"])
    run.mkdir(parents=True, exist_ok=False)
    print("train", n, "val", len(val["truth"]), "A+C", sum(p.numel() for p in net.parameters()))
    best = float("inf")
    start = time.perf_counter()
    history = []
    for epoch in range(1, epochs+1):
        net.train()
        order = torch.randperm(n, device="cuda")
        for group in order[:n//64*64].split(64):
            opt.zero_grad(set_to_none=True)
            count = train["valid"].index_select(0, group).any(-1).sum().clamp_min(1)
            for ids in group.split(32):
                loss, _ = batch_loss(net, train, ids)
                (loss/count).backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.)
            opt.step()
        schedule.step()
        score = validation(net, val)
        if not np.isfinite(score):
            raise ArithmeticError("nonfinite validation loss")
        stats = dict(epoch=epoch, loss=score, elapsed_s=round(time.perf_counter()-start, 2),
                     allocated_mib=torch.cuda.max_memory_allocated()/2**20,
                     reserved_mib=torch.cuda.max_memory_reserved()/2**20)
        print(stats, flush=True)
        history.append(stats)
        if score < best:
            best = score
            torch.save(dict(model=net.state_dict(), epoch=epoch, loss=best,
                            train=[p.stem for p in paths["train"]], val=[p.stem for p in paths["val"]]),
                       run/"best.pt")
        (run/"history.json").write_text(json.dumps(history, indent=2), encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=OUT)
    parser.add_argument("--run", type=Path, default=OUT/"fit")
    parser.add_argument("--epochs", type=int, default=16)
    args = parser.parse_args()
    fit(args.root, args.run, args.epochs)
