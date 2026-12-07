"""Train the future occupancy head (encoder A, C10 GT grids) on the packed game caches.

    .venv-cuda/Scripts/python -m bev.train_world --run runs/bev/wm/a1 [--epochs 24] [--resume]

Data: every runs/bev/game/<recording>/bev_cache; whole recordings are held out (--val). The run
folder gets config.json, train.log, metrics.jsonl (one line per epoch), last.pt (every --save-min
minutes and at each epoch end) and best.pt (lowest validation loss). --resume continues last.pt from
the batch it stopped at (the epoch's order is a function of the seed and the epoch).

The game comes first: every --game-check-s the run looks for eurotrucks2.exe; when it is there the
run saves last.pt and exits with code 3 (--wait-game: it waits instead, polling every 300 s, with
the model and optimizer moved off the GPU, then continues).
"""
import argparse
import json
import math
import pathlib
import subprocess
import sys
import time
import zlib

import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset

from bev import cache
from bev import grid as G
from bev.world_model import OccupancyForecaster, world_model_loss

HERE = pathlib.Path(__file__).resolve().parent
GAME_ROOT = HERE.parent / "runs" / "bev" / "game"
VAL_DEFAULT = ("20261207-021022-6a40681f", "20261207-213520-df755633")
GAME_EXE = "eurotrucks2.exe"
YIELD_EXIT = 3


def game_running():
    out = subprocess.run(["tasklist", "/FI", f"IMAGENAME eq {GAME_EXE}", "/NH"], capture_output=True, text=True,
                         creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    return GAME_EXE.lower() in out.stdout.lower()


def drives(root=GAME_ROOT):
    return sorted(p.name for p in pathlib.Path(root).iterdir() if (p / "bev_cache" / "cache.json").exists())


class CacheSet(Dataset):
    """Samples with a target of some recordings' caches, the compressed records held in memory."""

    def __init__(self, names, root=GAME_ROOT):
        self.blobs, self.index, self.names = [], [], list(names)
        for d, name in enumerate(self.names):
            out = pathlib.Path(root) / name / "bev_cache"
            offsets = np.load(out / "offsets.npy")
            data = (out / "grids.bin").read_bytes()
            blobs = [data[offsets[k]:offsets[k + 1]] for k in range(len(offsets) - 1)]
            self.blobs.append(blobs)
            for k, b in enumerate(blobs):
                if cache.HEADER.unpack_from(zlib.decompressobj().decompress(b, cache.HEADER.size))[0]:
                    self.index.append((d, k))

    def __len__(self):
        return len(self.index)

    def __getitem__(self, i):
        d, k = self.index[i]
        inputs, target, known = cache.unpack(self.blobs[d][k])
        return (torch.from_numpy(inputs).half(), torch.from_numpy(target).half(), torch.from_numpy(known).to(torch.uint8),
                torch.tensor([d, k]))


def to_device(batch, device):
    x, target, known, ids = batch
    return (x.to(device, non_blocking=True).float(), target.to(device, non_blocking=True).float(),
            known.to(device, non_blocking=True).float(), ids)


VY_INPUT = (13, 19, 25)
VY_TARGET = 3


def mirror(x, target, known, flip):
    """Samples where flip is true mirrored across the ego's x axis (y -> -y: columns reversed, vy negated);
    the grid's y range is symmetric about 0."""
    if not flip.any():
        return x, target, known
    x, target, known = x.clone(), target.clone(), known.clone()
    x[flip] = x[flip].flip(-1)
    x[flip.nonzero(as_tuple=True)[0][:, None], torch.tensor(VY_INPUT, device=x.device)] *= -1
    target[flip] = target[flip].flip(-1)
    target[flip, :, VY_TARGET] *= -1
    known[flip] = known[flip].flip(-1)
    return x, target, known


class OrderSampler(torch.utils.data.Sampler):
    """The indices of the current epoch's remaining batches (set before each epoch)."""

    def __init__(self):
        self.order = []

    def __iter__(self):
        return iter(self.order)

    def __len__(self):
        return len(self.order)


def epoch_order(n, seed, epoch):
    g = torch.Generator().manual_seed(seed * 1000003 + epoch)
    return torch.randperm(n, generator=g).tolist()


def save(path, model, opt, scaler, state):
    tmp = path.with_suffix(".tmp")
    torch.save({"model": {k: v.detach().cpu() for k, v in model.state_dict().items()},
                "opt": opt.state_dict(), "scaler": scaler.state_dict(), "state": state}, tmp)
    tmp.replace(path)


def load_model(path, device="cpu"):
    ck = torch.load(path, map_location="cpu", weights_only=False)
    cfg = ck["state"]["config"]
    model = OccupancyForecaster(d_model=cfg["d_model"], mixer_layers=cfg["mixer_layers"], heads=cfg["heads"],
                                c_full=cfg.get("c_full", 0), prior=cfg.get("prior") == "cv")
    model.load_state_dict(ck["model"])
    return model.to(device).eval(), ck["state"]


def lr_at(step, total, base, warmup):
    if step < warmup:
        return base * (step + 1) / warmup
    return base * 0.5 * (1 + math.cos(math.pi * min(1.0, (step - warmup) / max(1, total - warmup))))


@torch.no_grad()
def validate(model, loader, device, amp):
    model.eval()
    tot, n = 0.0, 0
    inter = torch.zeros(G.FUTURE_STEPS, dtype=torch.float64, device=device)
    union = torch.zeros_like(inter)
    for batch in loader:
        x, target, known, _ = to_device(batch, device)
        with torch.autocast(device.type, dtype=torch.float16, enabled=amp):
            occ, vel = model(x)
        occ, vel = occ.float(), vel.float()
        tot += float(world_model_loss(occ, vel, target, known)) * len(x)
        n += len(x)
        p, t, m = occ[:, :, 0] > 0, target[:, :, 0] > 0.5, known > 0.5
        inter += (p & t & m).sum((0, 2, 3)).double()
        union += ((p | t) & m).sum((0, 2, 3)).double()
    model.train()
    return tot / max(1, n), (inter / union.clamp_min(1)).tolist()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True)
    ap.add_argument("--root", default=str(GAME_ROOT))
    ap.add_argument("--val", default=",".join(VAL_DEFAULT), help="held-out recordings, comma separated")
    ap.add_argument("--epochs", type=int, default=24)
    ap.add_argument("--batch", type=int, default=12)
    ap.add_argument("--lr", type=float, default=4e-4)
    ap.add_argument("--wd", type=float, default=1e-4)
    ap.add_argument("--warmup", type=int, default=300)
    ap.add_argument("--d-model", type=int, default=128)
    ap.add_argument("--mixer-layers", type=int, default=2)
    ap.add_argument("--heads", type=int, default=4)
    ap.add_argument("--c-full", type=int, default=32, help="full-resolution grid feature channels (0: none)")
    ap.add_argument("--prior", default="none", choices=("none", "cv"), help="cv: learn the correction to the grid's constant velocity")
    ap.add_argument("--pos-weight", type=float, default=6.0)
    ap.add_argument("--mirror", type=float, default=0.0, help="share of training samples mirrored left-right")
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-amp", action="store_true")
    ap.add_argument("--save-min", type=float, default=5.0)
    ap.add_argument("--game-check-s", type=float, default=20.0)
    ap.add_argument("--wait-game", action="store_true")
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--max-batches", type=int, default=0, help="stop each epoch after this many (smoke runs)")
    ap.add_argument("--device", default="auto", choices=("auto", "cuda", "cpu"))
    args = ap.parse_args(argv)

    run = pathlib.Path(args.run)
    run.mkdir(parents=True, exist_ok=True)
    logf = open(run / "train.log", "a", encoding="utf-8")

    def log(*parts):
        line = time.strftime("%H:%M:%S ") + " ".join(str(p) for p in parts)
        print(line, flush=True)
        logf.write(line + "\n")
        logf.flush()

    if game_running():
        log(f"{GAME_EXE} is running: not starting")
        return YIELD_EXIT
    from devices import describe, pick
    device = pick(args.device, log)
    amp = device.type == "cuda" and not args.no_amp
    torch.manual_seed(args.seed)
    val_names = [v for v in args.val.split(",") if v]
    all_names = drives(args.root)
    missing = [v for v in val_names if v not in all_names]
    if missing:
        raise SystemExit(f"held-out recordings without a cache: {missing}")
    train_names = [n for n in all_names if n not in val_names]
    t0 = time.time()
    train_set, val_set = CacheSet(train_names, args.root), CacheSet(val_names, args.root)
    log(f"device {describe(device)}, amp {amp}; train {len(train_set)} samples from {len(train_names)} recordings, "
        f"validation {len(val_set)} from {val_names}; loaded in {time.time() - t0:.1f} s")
    config = {k.replace("-", "_"): v for k, v in vars(args).items()}
    config.update(train=train_names, val_names=val_names, n_train=len(train_set), n_val=len(val_set))

    model = OccupancyForecaster(d_model=args.d_model, mixer_layers=args.mixer_layers, heads=args.heads,
                                c_full=args.c_full, prior=args.prior == "cv").to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=args.wd)
    scaler = torch.amp.GradScaler(device.type, enabled=amp)
    n_params = sum(p.numel() for p in model.parameters())
    per_epoch = len(train_set) // args.batch
    if args.max_batches:
        per_epoch = min(per_epoch, args.max_batches)
    total = per_epoch * args.epochs
    state = {"epoch": 0, "batch": 0, "step": 0, "best_val": math.inf, "train_s": 0.0, "config": config,
             "n_params": n_params, "peak_mib": 0.0}
    if args.resume and (run / "last.pt").exists():
        ck = torch.load(run / "last.pt", map_location="cpu", weights_only=False)
        model.load_state_dict(ck["model"])
        opt.load_state_dict(ck["opt"])
        scaler.load_state_dict(ck["scaler"])
        state.update({k: v for k, v in ck["state"].items() if k != "config"})
        log(f"resumed at epoch {state['epoch']} batch {state['batch']} (step {state['step']})")
    (run / "config.json").write_text(json.dumps(dict(config, n_params=n_params), indent=1), encoding="utf-8")
    log(f"OccupancyForecaster d_model {args.d_model}, mixer {args.mixer_layers}, full {args.c_full}, prior {args.prior}, {n_params / 1e6:.2f} M parameters; "
        f"{per_epoch} batches of {args.batch} per epoch, {args.epochs} epochs")

    val_loader = DataLoader(val_set, batch_size=args.batch, shuffle=False, num_workers=min(2, args.workers),
                            pin_memory=device.type == "cuda", persistent_workers=args.workers > 0)
    sampler = OrderSampler()
    loader = DataLoader(train_set, batch_size=args.batch, sampler=sampler, num_workers=args.workers,
                        pin_memory=device.type == "cuda", drop_last=True, persistent_workers=args.workers > 0)
    last_save, last_check = time.time(), time.time()
    if device.type == "cuda":
        torch.cuda.reset_peak_memory_stats(device)

    def checkpoint(name="last.pt"):
        if device.type == "cuda":
            state["peak_mib"] = max(state["peak_mib"], torch.cuda.max_memory_allocated(device) / 2**20)
        save(run / name, model, opt, scaler, state)

    model.train()
    while state["epoch"] < args.epochs:
        epoch = state["epoch"]
        sampler.order = epoch_order(len(train_set), args.seed, epoch)[state["batch"] * args.batch:per_epoch * args.batch]
        t_ep, run_loss, n_loss = time.time(), 0.0, 0
        for batch in loader:
            x, target, known, _ = to_device(batch, device)
            if args.mirror > 0:
                x, target, known = mirror(x, target, known, torch.rand(len(x), device=device) < args.mirror)
            for group in opt.param_groups:
                group["lr"] = lr_at(state["step"], total, args.lr, args.warmup)
            with torch.autocast(device.type, dtype=torch.float16, enabled=amp):
                occ, vel = model(x)
            loss = world_model_loss(occ.float(), vel.float(), target, known, pos_weight=args.pos_weight)
            opt.zero_grad(set_to_none=True)
            scaler.scale(loss).backward()
            scaler.unscale_(opt)
            torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            scaler.step(opt)
            scaler.update()
            run_loss += float(loss.detach())
            n_loss += 1
            state["batch"] += 1
            state["step"] += 1
            now = time.time()
            if state["step"] % 50 == 0:
                log(f"epoch {epoch} batch {state['batch']}/{per_epoch} loss {run_loss / n_loss:.4f} "
                    f"lr {opt.param_groups[0]['lr']:.2e} {n_loss * args.batch / (now - t_ep):.1f} samples/s")
            if now - last_check >= args.game_check_s:
                last_check = now
                if game_running():
                    state["train_s"] += now - t_ep
                    checkpoint()
                    log(f"{GAME_EXE} started: saved last.pt at epoch {epoch} batch {state['batch']}")
                    if not args.wait_game:
                        return YIELD_EXIT
                    model.cpu()
                    for st in opt.state.values():
                        for k, v in st.items():
                            if torch.is_tensor(v):
                                st[k] = v.cpu()
                    del x, target, known, occ, vel, loss
                    torch.cuda.empty_cache()
                    while game_running():
                        time.sleep(300)
                    log("game gone: continuing")
                    model.to(device)
                    for st in opt.state.values():
                        for k, v in st.items():
                            if torch.is_tensor(v):
                                st[k] = v.to(device)
                    t_ep = time.time()
                    continue
            if now - last_save >= args.save_min * 60:
                last_save = now
                state["train_s"] += now - t_ep
                t_ep = now
                checkpoint()
        state["train_s"] += time.time() - t_ep
        val_loss, val_iou = validate(model, val_loader, device, amp)
        rec = {"epoch": epoch, "train_loss": run_loss / max(1, n_loss), "val_loss": val_loss,
               "val_iou_logit0": [round(v, 4) for v in val_iou], "train_s": round(state["train_s"], 1),
               "peak_mib": round(torch.cuda.max_memory_allocated(device) / 2**20, 1) if device.type == "cuda" else 0}
        with open(run / "metrics.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(rec) + "\n")
        log(f"epoch {epoch} done: train {rec['train_loss']:.4f} val {val_loss:.4f} IoU(0.5 s, 2 s, 6 s) "
            f"{val_iou[0]:.3f} {val_iou[3]:.3f} {val_iou[11]:.3f}")
        state["epoch"] += 1
        state["batch"] = 0
        if val_loss < state["best_val"]:
            state["best_val"] = val_loss
            checkpoint("best.pt")
        checkpoint()
        last_save = time.time()
    log(f"done: {state['train_s'] / 60:.1f} min of training, peak GPU {state['peak_mib']:.0f} MiB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
