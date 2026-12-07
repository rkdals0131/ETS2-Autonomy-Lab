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
import importlib.util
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


PLANES_IN = len(cache.BINARY)
CHANNELS_IN = len(G.CHANNELS)
X_CELLS = CHANNELS_IN * cache.PLANE
T_CELLS = 4 * G.FUTURE_STEPS * cache.PLANE
X_BIT_DEST = torch.tensor(cache.BINARY)
T_BIT_DEST = torch.tensor([4 * k + c for k in range(G.FUTURE_STEPS) for c in (0, 1)])
T_BIT_SRC = torch.tensor([PLANES_IN + 3 * k + c for k in range(G.FUTURE_STEPS) for c in (0, 1)])
UNKNOWN_SRC = torch.tensor([PLANES_IN + 3 * k + 2 for k in range(G.FUTURE_STEPS)])
BIT_SHIFTS = torch.arange(7, -1, -1, dtype=torch.uint8)


def sparse_record(blob):
    """A cache record as its packed bit planes and the flat positions and values of its velocities
    (position p < X_CELLS: inputs [28, H, W]; else target [12, 4, H, W] at p - X_CELLS): what
    cache.unpack builds, without building it."""
    raw = zlib.decompress(blob)
    has_target, n_bits = cache.HEADER.unpack_from(raw)
    assert has_target
    bits = np.frombuffer(raw, np.uint8, n_bits, cache.HEADER.size)
    vel = np.frombuffer(raw, np.float16, offset=cache.HEADER.size + n_bits).reshape(-1, 2)
    planes = np.unpackbits(bits).reshape(-1, cache.PLANE)
    cells = [np.flatnonzero(planes[s].any(0)) for s in cache.OCC_PLANES]
    cells += [np.flatnonzero(planes[PLANES_IN + 3 * k]) for k in range(G.FUTURE_STEPS)]
    first = [vx for _, vx in cache.OBJECT_FRAMES] + [CHANNELS_IN + 4 * k + 2 for k in range(G.FUTURE_STEPS)]
    pos = np.concatenate([np.concatenate([c + ch * cache.PLANE, c + (ch + 1) * cache.PLANE]) for c, ch in zip(cells, first)])
    at = np.cumsum([0] + [len(c) for c in cells])
    val = np.concatenate([np.concatenate([vel[a:b, 0], vel[a:b, 1]]) for a, b in zip(at, at[1:])])
    return bits, pos.astype(np.int32), val


class CacheSet(Dataset):
    """Samples with a target of some recordings' caches. Holds paths and offsets; each process maps
    grids.bin itself."""

    def __init__(self, names, root=GAME_ROOT):
        self.files, self.offsets, self.index, self.names = [], [], [], list(names)
        self._maps = None
        for d, name in enumerate(self.names):
            out = pathlib.Path(root) / name / "bev_cache"
            offsets = np.load(out / "offsets.npy")
            data = (out / "grids.bin").read_bytes()
            self.files.append(str(out / "grids.bin"))
            self.offsets.append(offsets)
            for k in range(len(offsets) - 1):
                if cache.HEADER.unpack_from(zlib.decompressobj().decompress(data[offsets[k]:offsets[k + 1]], cache.HEADER.size))[0]:
                    self.index.append((d, k))

    def __getstate__(self):
        return dict(self.__dict__, _maps=None)

    def blob(self, d, k):
        if self._maps is None:
            self._maps = [np.memmap(f, np.uint8, "r") for f in self.files]
        return self._maps[d][self.offsets[d][k]:self.offsets[d][k + 1]]

    def __len__(self):
        return len(self.index)

    def __getitem__(self, i):
        d, k = self.index[i]
        bits, pos, val = sparse_record(self.blob(d, k))
        return bits, pos, val, (d, k)


def collate(items):
    """Bits stacked; velocity positions padded to the longest with -1."""
    n = max(len(it[1]) for it in items)
    pos = np.full((len(items), n), -1, np.int32)
    val = np.zeros((len(items), n), np.float16)
    for r, (_, p, v, _) in enumerate(items):
        pos[r, :len(p)], val[r, :len(v)] = p, v
    return (torch.from_numpy(np.stack([it[0] for it in items])), torch.from_numpy(pos), torch.from_numpy(val),
            torch.tensor([it[3] for it in items]))


def to_device(batch, device):
    """(x [B, 28, H, W], target [B, 12, 4, H, W], known [B, 12, H, W], ids) in float32 on device, equal
    to cache.unpack's arrays."""
    bits, pos, val, ids = batch
    b = len(bits)
    bits, pos, val = (t.to(device, non_blocking=True) for t in (bits, pos, val))
    planes = ((bits[:, :, None] >> BIT_SHIFTS.to(device)) & 1).view(b, -1, cache.PLANE)
    flat = torch.zeros(b * (X_CELLS + T_CELLS) + 1, device=device)
    x = flat[:b * X_CELLS].view(b, CHANNELS_IN, cache.PLANE)
    target = flat[b * X_CELLS:-1].view(b, 4 * G.FUTURE_STEPS, cache.PLANE)
    x.index_copy_(1, X_BIT_DEST.to(device), planes[:, :PLANES_IN].float())
    target.index_copy_(1, T_BIT_DEST.to(device), planes.index_select(1, T_BIT_SRC.to(device)).float())
    pos = pos.long()
    row = torch.arange(b, device=device)[:, None]
    dest = torch.where(pos < X_CELLS, row * X_CELLS + pos, b * X_CELLS + row * T_CELLS + pos - X_CELLS)
    flat.scatter_(0, torch.where(pos >= 0, dest, len(flat) - 1).view(-1), val.float().view(-1))
    known = 1 - planes.index_select(1, UNKNOWN_SRC.to(device)).float()
    return (x.view(b, CHANNELS_IN, G.ROWS, G.COLS), target.view(b, G.FUTURE_STEPS, 4, G.ROWS, G.COLS),
            known.view(b, G.FUTURE_STEPS, G.ROWS, G.COLS), ids)


VY_INPUT = (13, 19, 25)
VY_TARGET = 3


def mirror(x, target, known, flip):
    """Samples where flip is true mirrored across the ego's x axis (y -> -y: columns reversed, vy negated);
    the grid's y range is symmetric about 0."""
    f = flip[:, None, None, None]
    sign = torch.where(flip, -1.0, 1.0).to(x.dtype)
    x = torch.where(f, x.flip(-1), x)
    for c in VY_INPUT:
        x[:, c] *= sign[:, None, None]
    target = torch.where(f[..., None], target.flip(-1), target)
    target[:, :, VY_TARGET] *= sign[:, None, None, None]
    known = torch.where(f, known.flip(-1), known)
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


AMP_DTYPES = {"bf16": torch.bfloat16, "fp16": torch.float16}


def set_tf32(on):
    """TF32 products for this training only; devices.pick sets matmul TF32 off for the BC/PPO runs."""
    torch.backends.cuda.matmul.allow_tf32 = on
    torch.backends.cudnn.allow_tf32 = on


@torch.no_grad()
def validate(model, loader, device, amp_dtype=None):
    model.eval()
    tot = torch.zeros((), dtype=torch.float64, device=device)
    n = 0
    inter = torch.zeros(G.FUTURE_STEPS, dtype=torch.float64, device=device)
    union = torch.zeros_like(inter)
    for batch in loader:
        x, target, known, _ = to_device(batch, device)
        with torch.autocast(device.type, dtype=amp_dtype or torch.float32, enabled=amp_dtype is not None):
            occ, vel = model(x)
        occ, vel = occ.float(), vel.float()
        tot += world_model_loss(occ, vel, target, known).double() * len(x)
        n += len(x)
        p, t, m = occ[:, :, 0] > 0, target[:, :, 0] > 0.5, known > 0.5
        inter += (p & t & m).sum((0, 2, 3)).double()
        union += ((p | t) & m).sum((0, 2, 3)).double()
    model.train()
    return float(tot) / max(1, n), (inter / union.clamp_min(1)).tolist()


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
    ap.add_argument("--amp-dtype", default="bf16", choices=tuple(AMP_DTYPES), help="autocast type (fp16 adds a GradScaler)")
    ap.add_argument("--no-tf32", action="store_true", help="full fp32 products (TF32 is on for this training by default)")
    ap.add_argument("--save-min", type=float, default=5.0)
    ap.add_argument("--game-check-s", type=float, default=20.0)
    ap.add_argument("--wait-game", action="store_true")
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--max-batches", type=int, default=0, help="stop each epoch after this many (smoke runs)")
    ap.add_argument("--device", default="auto", choices=("auto", "cuda", "cpu"))
    ap.add_argument("--compile", action=argparse.BooleanOptionalAction, default=None,
                    help="torch.compile the training step (default: on with CUDA when triton is installed)")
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
    amp_dtype = AMP_DTYPES[args.amp_dtype] if amp else None
    compile_step = args.compile if args.compile is not None else device.type == "cuda" and importlib.util.find_spec("triton") is not None
    if device.type == "cuda":
        set_tf32(not args.no_tf32)
        torch.backends.cudnn.benchmark = True
    torch.manual_seed(args.seed)
    val_names = [v for v in args.val.split(",") if v]
    all_names = drives(args.root)
    missing = [v for v in val_names if v not in all_names]
    if missing:
        raise SystemExit(f"held-out recordings without a cache: {missing}")
    train_names = [n for n in all_names if n not in val_names]
    t0 = time.time()
    train_set, val_set = CacheSet(train_names, args.root), CacheSet(val_names, args.root)
    log(f"device {describe(device)}, amp {args.amp_dtype if amp else 'off'}, tf32 {device.type == 'cuda' and not args.no_tf32}, compile {compile_step}; train {len(train_set)} samples from {len(train_names)} recordings, "
        f"validation {len(val_set)} from {val_names}; loaded in {time.time() - t0:.1f} s")
    config = {k.replace("-", "_"): v for k, v in vars(args).items()}
    config.update(train=train_names, val_names=val_names, n_train=len(train_set), n_val=len(val_set), compile=compile_step)

    model = OccupancyForecaster(d_model=args.d_model, mixer_layers=args.mixer_layers, heads=args.heads,
                                c_full=args.c_full, prior=args.prior == "cv").to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=args.wd, fused=device.type == "cuda")
    scaler = torch.amp.GradScaler(device.type, enabled=amp_dtype == torch.float16)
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
        if scaler.is_enabled() and ck["scaler"]:
            scaler.load_state_dict(ck["scaler"])
        state.update({k: v for k, v in ck["state"].items() if k != "config"})
        log(f"resumed at epoch {state['epoch']} batch {state['batch']} (step {state['step']})")
    (run / "config.json").write_text(json.dumps(dict(config, n_params=n_params), indent=1), encoding="utf-8")
    log(f"OccupancyForecaster d_model {args.d_model}, mixer {args.mixer_layers}, full {args.c_full}, prior {args.prior}, {n_params / 1e6:.2f} M parameters; "
        f"{per_epoch} batches of {args.batch} per epoch, {args.epochs} epochs")

    def forward_loss(x, target, known):
        with torch.autocast(device.type, dtype=amp_dtype or torch.float32, enabled=amp):
            occ, vel = model(x)
        return world_model_loss(occ.float(), vel.float(), target, known, pos_weight=args.pos_weight)

    train_loss = torch.compile(forward_loss) if compile_step else forward_loss

    val_loader = DataLoader(val_set, batch_size=args.batch, shuffle=False, num_workers=min(2, args.workers), collate_fn=collate,
                            pin_memory=device.type == "cuda", persistent_workers=args.workers > 0)
    sampler = OrderSampler()
    loader = DataLoader(train_set, batch_size=args.batch, sampler=sampler, num_workers=args.workers, collate_fn=collate,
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
        t_ep, n_loss = time.time(), 0
        run_loss = torch.zeros((), dtype=torch.float64, device=device)
        for batch in loader:
            x, target, known, _ = to_device(batch, device)
            if args.mirror > 0:
                x, target, known = mirror(x, target, known, torch.rand(len(x), device=device) < args.mirror)
            for group in opt.param_groups:
                group["lr"] = lr_at(state["step"], total, args.lr, args.warmup)
            loss = train_loss(x, target, known)
            opt.zero_grad(set_to_none=True)
            scaler.scale(loss).backward()
            scaler.unscale_(opt)
            torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            scaler.step(opt)
            scaler.update()
            run_loss += loss.detach()
            n_loss += 1
            state["batch"] += 1
            state["step"] += 1
            now = time.time()
            if state["step"] % 50 == 0:
                log(f"epoch {epoch} batch {state['batch']}/{per_epoch} loss {float(run_loss) / n_loss:.4f} "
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
                    del x, target, known, loss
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
        val_loss, val_iou = validate(model, val_loader, device, amp_dtype)
        rec = {"epoch": epoch, "train_loss": float(run_loss) / max(1, n_loss), "val_loss": val_loss,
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
