"""Learn follower speed from game observations and response differences from paired plans."""
import argparse
import json
from pathlib import Path
import sys
from typing import NamedTuple

import numpy as np
import torch
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from torch import nn
from torch.nn import functional as F

from bev.agents import KIND_SLOT, STEP_S
from sim_world.dynamics import Config
from . import response, traffic_fit, vehicle_response
from .interaction_data import OBS
from .train_interaction import load

sys.path.append(str(Path(__file__).resolve().parents[3]/"tools"))
import recorded_names  # noqa: E402


def plans(speed, acceleration, requests, cfg):
    """Two one-second commands per branch. Sample realized speeds on the C7 grid."""
    v, a = speed[:, None], acceleration[:, None]
    values = [np.broadcast_to(v, requests.shape[:2])]
    for u in requests.transpose(2, 0, 1):
        for j in range(50):
            v, a = vehicle_response.longitudinal_step(v, a, u, cfg.accel_lag_s)
            if (j+1) % 25 == 0:
                values.append(v)
    return np.stack(values, -1)


class Examples(NamedTuple):
    context: torch.Tensor
    speed: torch.Tensor
    changes: torch.Tensor
    observed: torch.Tensor
    continuous: torch.Tensor
    difference: torch.Tensor
    minimum_gap: torch.Tensor

    def without_scene(self, width):
        context = self.context.clone()
        context[:, :width] = 0
        return self._replace(context=context)


@torch.no_grad()
def encode(encoder, inputs, frames, slots, device):
    """One pass per frame even when multiple vehicles follow the rig."""
    unique, inverse = np.unique(frames, return_inverse=True)
    rows = []
    for start in range(0, len(unique), 96):
        at = unique[start:start+96]
        idx = (inverse >= start) & (inverse < start+len(at))
        scene = encoder(*(torch.from_numpy(inputs[k][at]).to(device) for k in OBS))
        rows.append(scene[inverse[idx]-start, slots[idx]].cpu())
    return torch.cat(rows).numpy()


def issued_speeds(recording, arrival):
    """Last published drive plan before C7 traffic receipt, aged to that observation."""
    result = np.full((len(arrival), 4), np.nan)
    with next((recording / "bag").glob("*.mcap")).open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        messages = ((msg.log_time / 1e9, text.data) for _, _, msg, text in
                    reader.iter_decoded_messages(topics=recorded_names.topics(["/ets2/planning/neural"])))
        current = None
        upcoming = next(messages, None)
        for i in np.argsort(arrival):
            # C7 rounds wall time to 1 ms. Exclude the ambiguous half millisecond at the cutoff.
            while upcoming and upcoming[0] <= arrival[i]-.0005:
                current, upcoming = upcoming, next(messages, None)
            if not current:
                continue
            received, payload = current
            plan = json.loads(payload)
            if plan.get("mode") != "drive" or not plan.get("traj"):
                continue
            age = (plan["answer_ns"]-plan["stamp_ns"])*1e-9 + (arrival[i]-received)
            if age > .3:
                continue
            traj = np.asarray(plan["traj"])
            grid = age + STEP_S*np.arange(1, 5)
            if grid[-1] <= traj[-1, 0]:
                result[i] = np.interp(grid, traj[:, 0], traj[:, 4])
    return result


def examples(path, encoder, device, rng, out, recording=None):
    with np.load(path) as f:
        inputs = {k: f[k] for k in OBS}
        follower = f["follower"]
        eligible = (follower[..., 6] > 0) & (follower[..., 4] >= 0) & (inputs["rig"][:, :1] > 0)
        i, j = np.where(eligible)
        if not len(i):
            return None
        z = encode(encoder, inputs, i, j, device)
        v, a, past, length, gap, lead, _ = follower[i, j].T
        features = response.features(v, a, past, length, gap, lead)
        context = np.column_stack((z, features))
        actors = inputs["a_feat"]
        ego = 10 * actors[:, 0, 12]
        acc = 3 * actors[:, 0, 13]
        cfg = Config()
        request = rng.uniform(cfg.accel_min, cfg.accel_max, (len(ego), 2, 2))
        pair = plans(ego, acc, request, cfg)[i]
        heavy = actors[i, j, 17+KIND_SLOT[1]]
        limit = 30 * inputs["rig"][i, 0]
        sim, clearance = traffic_fit.follow(heavy[:, None], limit[:, None], gap[:, None], v[:, None], pair)

        np.savez_compressed(out / path.name, frame=i, slot=j, request=request[i], speed=pair,
                            follower=sim, minimum_gap=clearance)

        matched = np.zeros_like(eligible)
        matched[tuple(f["replay"][:, :2].astype(int).T)] = True
        driven = f["driven"][i]
        y = f["truth"][i, j, :4, 2]
        traces = [driven[:, None], pair[..., 1:]]
        if recording is not None:
            traces.append(issued_speeds(recording, f["arrival"][i])[:, None])
        changes = np.concatenate(traces, 1) - ego[i, None, None]
        return Examples(*(torch.from_numpy(x.astype(np.float32)) for x in
                          (context, v, changes, y, matched[i, j], sim[:, 1]-sim[:, 0], clearance)))


def combine(drives):
    return Examples(*(torch.cat(group) for group in zip(*drives)))


class PlanResponse(nn.Module):
    """Predict speed quantiles for each candidate using only its prefix through that time."""
    def __init__(self, inputs):
        super().__init__()
        self.initial = nn.Sequential(nn.Linear(inputs, 32), nn.Tanh())
        self.advance = nn.GRU(1, 32, batch_first=True)
        self.readout = nn.Linear(32, 3)

    def forward(self, context, speed, changes):
        batch, count, steps = changes.shape
        state = self.initial(context).repeat_interleave(count, dim=0)
        out, _ = self.advance(changes.reshape(batch*count, steps, 1), state[None])
        dv, low, high = self.readout(out).reshape(batch, count, steps, 3).unbind(-1)
        middle = speed[:, None, None] + STEP_S * dv.cumsum(-1)
        return torch.stack((middle-F.softplus(low), middle, middle+F.softplus(high)), -1).clamp_min(0)


def game_loss(pred, target):
    err = target[..., None]-pred
    q = pred.new_tensor([.1, .5, .9])
    return torch.maximum(q*err, (q-1)*err).mean()


def fit(train, val, mode, seed, epochs):
    torch.manual_seed(seed)
    model = PlanResponse(train.context.shape[1])
    opt = torch.optim.AdamW(model.parameters(), lr=.003)
    best = float("inf")
    visible = val.continuous.bool()
    val_context = val.context[visible]
    action = val.changes[visible, :1]
    if mode == "blind":
        action = torch.zeros_like(action)
    for epoch in range(epochs):
        model.train()
        for ix in torch.randperm(len(train.speed)).chunk((len(train.speed)+255)//256):
            d = Examples(*(x[ix] for x in train))
            use = d.continuous.bool()
            valid = (d.minimum_gap > 0).all(1) & (mode == "joint")
            if not use.any() and not valid.any():
                continue
            changes = d.changes if valid.any() else d.changes[:, :1]
            if mode == "blind":
                changes = torch.zeros_like(changes)
            pred = model(d.context, d.speed, changes)
            loss = game_loss(pred[use, 0], d.observed[use]) if use.any() else 0.
            if valid.any():
                effect = pred[valid, 2, :, 1] - pred[valid, 1, :, 1]
                loss = loss + F.l1_loss(effect, d.difference[valid])
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
        model.eval()
        with torch.no_grad():
            pred = model(val_context, val.speed[visible], action)
            score = game_loss(pred[:, 0], val.observed[visible]).item()
        if score < best:
            best = score
            state = dict(model={k: v.clone() for k, v in model.state_dict().items()},
                         epoch=epoch+1, val=score, mode=mode, seed=seed, inputs=val_context.shape[1])
    model.load_state_dict(state["model"])
    return model, state


def plan_slope(d):
    """Fit one sensitivity for all traffic, without any scene information."""
    use = (d.minimum_gap > 0).all(1)
    delta = d.changes[use, 2, -1] - d.changes[use, 1, -1]
    return (delta @ d.difference[use, -1]) / (delta @ delta)


@torch.no_grad()
def evaluate(model, d, mode, slope):
    plans_in = d.changes[:, :3]
    if mode == "blind":
        plans_in = torch.zeros_like(plans_in)
    context = d.context
    forecast = model(context, d.speed, plans_in)
    seen = d.continuous.bool()
    low, median, high = forecast[seen, 0, -1].unbind(-1)
    truth = d.observed[seen, -1]
    hold = model(context[seen], d.speed[seen], torch.zeros_like(plans_in[seen, :1]))[:, 0, -1, 1]
    valid = (d.minimum_gap > 0).all(1)
    target = d.difference[valid, -1]
    effect = forecast[valid, 2, -1, 1] - forecast[valid, 1, -1, 1]
    constant = slope * (d.changes[valid, 2, -1] - d.changes[valid, 1, -1])
    # Recorded speeds have centimetre-per-second resolution.
    changed = target.mul(100).round() != 0
    distinct = (d.changes[valid, 2] != d.changes[valid, 1]).any(1)
    quiet = distinct & ~changed

    def mean(x):
        return float(x.float().mean()) if x.numel() else None

    issued = {}
    if d.changes.shape[1] > 3:
        use = seen & torch.isfinite(d.changes[:, 3, -1])
        if use.any():
            change = d.changes[use, 3:4]
            action = change if mode != "blind" else torch.zeros_like(change)
            speed = model(context[use], d.speed[use], action)[:, 0, -1, 1]
            issued = dict(issued=int(use.sum()), issued_mae=mean(abs(speed-d.observed[use, -1])),
                          realized_mae=mean(abs(forecast[use, 0, -1, 1]-d.observed[use, -1])),
                          plan_error=mean(abs(change[:, 0, -1]-d.changes[use, 0, -1])))
    return dict(**issued, observed=len(truth), game_mae=mean(abs(median-truth)), hold_mae=mean(abs(hold-truth)),
                coverage=mean((truth >= low) & (truth <= high)), width=mean(high-low),
                pairs=len(target), contacts=int((~valid).sum()), changed=int(changed.sum()),
                quiet=int(quiet.sum()), identical=int((~distinct).sum()), signal=mean(abs(target)),
                slope_mae=mean(abs(constant-target)), effect_mae=mean(abs(effect-target)),
                swap_mae=mean(abs(effect+target)), quiet_mae=mean(abs(effect[quiet])),
                direction=mean(effect[changed].sign() == target[changed].sign()))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--encoder", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--plans", nargs="+", type=Path, default=[], help="evaluation recordings with policy drive answers")
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--seeds", nargs="+", type=int, default=[0, 1, 2])
    args = ap.parse_args()
    torch.set_num_threads(2)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    net, state = load(args.encoder, device)
    args.out.mkdir(parents=True)
    rng = np.random.default_rng(0)

    def read(name, recording=None):
        return examples(args.data / (name+".npz"), net.encoder, device, rng, args.out, recording)

    def split(names):
        return combine([d for name in names if (d := read(name)) is not None])

    train, val = split(state["train"]), split(state["val"])
    slope = plan_slope(train)
    print("train, validation, slope", len(train.speed), len(val.speed), float(slope), flush=True)
    width = net.encoder.norm.normalized_shape[0]
    heads = {}
    for source in ("scene", "local"):
        x, y = (train, val) if source == "scene" else (train.without_scene(width), val.without_scene(width))
        for seed in args.seeds:
            for mode in ("blind", "game", "joint"):
                name = f"{source}-{mode}-{seed}"
                model, checkpoint = fit(x, y, mode, seed, args.epochs)
                torch.save(dict(**checkpoint, source=source, encoder=str(args.encoder)), args.out / (name+".pt"))
                print(name, checkpoint["epoch"], checkpoint["val"], flush=True)
                heads[name] = (model, mode, source)

    held = sorted({p.stem for p in args.data.glob("*.npz")} - set(state["train"]+state["val"]))
    results = {}
    recordings = {p.name: p for p in args.plans}
    for name in held:
        d = read(name, recordings.get(name))
        if d is None:
            continue
        inputs = {"scene": d, "local": d.without_scene(width)}
        results[name] = {key: evaluate(model, inputs[source], mode, slope)
                         for key, (model, mode, source) in heads.items()}
        print(name, {key: row["effect_mae"] for key, row in results[name].items()}, flush=True)
    (args.out / "metrics.json").write_text(json.dumps(results, indent=2, allow_nan=False), encoding="utf8")


if __name__ == "__main__":
    main()
