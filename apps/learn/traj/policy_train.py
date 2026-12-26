"""Chronological World pretraining and verified CityVec joint supervision."""
import argparse
import subprocess
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch.nn import functional as F

from . import motion_model, policy_model
from .observation import SHAPES


def training_commit():
    return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=Path(__file__).parent, text=True).strip()


def actor_batch(model, data, *, conditional=True):
    enc = model.encoder(data)
    ids = motion_model.relevant(data)
    plans = data["condition"][:, None] if conditional else None
    future, logits, active = model.world(data, enc, ids, plans)
    truth = motion_model.take(data["truth"], ids)
    valid = motion_model.take(data["valid"], ids) & active[..., None]
    return future[:, 0], logits, truth, valid, ids


def forecast_terms(model, data, *, conditional=True):
    future, logits, truth, valid, _ = actor_batch(model, data, conditional=conditional)
    delta = future[..., :2] - truth[:, :, None]
    logstd = future[..., 4:]
    nll = (.5*(delta*(-logstd).exp()).square()+logstd).sum(-1) + np.log(2*np.pi)
    count = valid.sum(-1)
    trajectory = (nll*valid[:, :, None]).sum(-1)
    logp = logits.log_softmax(-1)
    winner = (delta.norm(dim=-1)*valid[:, :, None]).sum(-1).argmin(-1)
    brier = (logp.exp()-F.one_hot(winner, policy_model.MODES)[:, None]).square().sum(-1)
    loss = -(logp-trajectory[:, None]).logsumexp(-1)/count[:, None].clamp_min(1)
    mask = (count > 0)[:, None]
    return (loss*mask).sum((0, 2)), (brier*mask).sum((0, 2)), mask.sum()


def forecast_loss(model, data):
    nll, brier, count = forecast_terms(model, data)
    return (nll+.1*brier).mean()/count.clamp_min(1)


def control_features(u):
    rate, accel = u.unbind(-1)
    gas = accel / torch.where(accel >= 0, policy_model.CFG.accel_max, -policy_model.CFG.accel_min)
    unit = torch.stack((rate/policy_model.P.STEER_RATE_MAX, gas), -1)
    return torch.cat((unit[..., :10, :]*3**.5, unit[..., 10:, :]), -2).flatten(2)


def coverage_loss(proposed, targets, passed, predicted_paths=None, paths=None, alternatives=None):
    """Match verified trajectories, using normalized actuator error only as an auxiliary cost."""
    cost = torch.cdist(control_features(proposed), control_features(targets)).square()
    cost = cost/(2*(targets.size(-2)+2*min(10, targets.size(-2))))
    if paths is not None:
        # Compare matching horizons at 1, 3, 5 and 8 s. Wrap headings across the branch cut.
        pred = predicted_paths[:, :, None, (9, 29, 49, 79), :4]
        ref = paths[:, None, :, (9, 29, 49, 79), :4]
        dx, dy, yaw, dv = (pred-ref).unbind(-1)
        seconds = dx.new_tensor([1., 3., 5., 8.])
        residual = torch.stack((dx/seconds, dy/seconds, 2*(yaw*.5).sin(), dv), -1)
        cost = .02*cost + F.smooth_l1_loss(residual, torch.zeros_like(residual),
                                         reduction="none").mean((-1, -2))
    remaining = cost.detach().masked_fill(~passed[:, None], torch.inf)
    loss = cost.new_zeros(())
    for _ in range(targets.size(1)):
        best, pair = remaining.flatten(1).min(1)
        loss = loss + (cost.flatten(1).gather(1, pair[:, None]).squeeze(1)*best.isfinite()).sum()
        remaining.scatter_(1, (pair//targets.size(1))[:, None, None].expand(-1, 1, targets.size(1)), torch.inf)
        remaining.scatter_(2, (pair%targets.size(1))[:, None, None].expand(-1, proposed.size(1), 1), torch.inf)
    cover = loss/passed.sum().clamp_min(1)
    if predicted_paths is None:
        return cover
    # Unassigned queries can still win at deployment. Allow verified alternatives.
    support = passed if alternatives is None else alternatives
    nearest = cost.masked_fill(~support[:, None], torch.inf).amin(-1)
    observed = support.any(1)
    precision = nearest.masked_fill(~observed[:, None], 0.).mean(1).sum()/observed.sum().clamp_min(1)
    return .5*(cover+precision)


def labels(city, feat):
    passed = city["passed"]
    clean = (city["collisions"] == 0) & (city["red"] == 0)
    eligible = torch.where(passed.any(1, keepdim=True), passed, clean)
    distance = city["distance"].float()
    if "entered" in city:
        # Only verified progress into the required adjacent lane counts on exit examples.
        distance = distance * city["entered"]
    goal = distance.masked_fill(~eligible, 0).amax(1, keepdim=True)
    progress = torch.where(goal > 1e-3, (distance/goal.clamp_min(1e-3)).clamp(0, 1), 0.)
    signal = (city["red"] == 0) & (feat[..., 6] == 0) & (feat[..., 7] == 0)
    safety = torch.stack(((city["collisions"] == 0).float(), (city["measured"] <= .05).float(),
                          signal.float(), (-.2*feat[..., 8]).exp()), -1)
    quality = policy_model.physical_quality(feat, progress, city["emergencies"] > 0)
    return safety, quality


def ranking(scores, safety, quality, city, predicted_value):
    """Regress score gaps. Compare both styles only for paired, measured futures."""
    if "returns" in city:
        valid = city["return_valid"].all(-1)
        value = city["returns"].mean(-1)
        value_loss = ((predicted_value-value).square()*valid).sum()/valid.sum().clamp_min(1)
        target = motion_model.total_score(safety, quality, value, 2.)
    else:
        valid = city["completed"] | ~city["passed"]
        value_loss = scores.new_zeros(())
        target = policy_model.driving_score(safety, quality)*city["passed"]
    # A witnessed violation establishes a zero score even if the branch stopped early.
    known = valid | (safety[..., :3] == 0).any(-1)
    pairs = (known[:, :, None] & known[:, None, :]).triu(1)
    error = scores-target
    gap = error[:, :, None]-error[:, None, :]
    loss = F.smooth_l1_loss(gap, torch.zeros_like(gap), beta=.1, reduction="none")
    return value_loss, (loss*pairs).sum()/pairs.sum().clamp_min(1)


def planner_loss(terms):
    return 3*terms["proposal"] + terms["safety"] + terms["quality"] + terms["value"] + terms["preference"]


def selection(row, baseline):
    if row["holdout_nll"] > baseline + .05:
        return float("inf")
    return row["val_planner"]


def losses(model, real, city):
    u = city["controls"]
    enc = model.encoder(city)
    _, predicted_paths, proposed, _ = model.proposal(city, enc)
    paths, angle = policy_model.rollout(city, u)
    short = "returns" not in city
    out = model.evaluate(city, enc, paths, u, angle, value_weight=0. if short else None)
    heads = out["heads"]
    safety, quality = labels(city, out["features"].detach())
    # An incomplete rollout can establish a violation, never an all-clear.
    known = city["completed"][..., None] | (safety == 0)
    bce = F.binary_cross_entropy(heads[..., :4], safety, reduction="none")
    complete = city["completed"]
    value, preference = ranking(out["scores"], safety, quality, city, heads[..., 8])
    anchored = isinstance(model.proposal, policy_model.IntentProposal)
    if short and anchored:
        # Eight-second measured progress, not a continuation return.
        value = ((heads[..., 8]-quality[..., 0]).square()*complete).sum()/complete.sum().clamp_min(1)
    # Use the same expert-only validation objective for both experiments.
    alternatives = city["passed"] if model.training and (anchored or model.proposal.lane_response is not None) else None
    terms = dict(
                proposal=coverage_loss(proposed, u, city.get("expert", city["passed"]), predicted_paths, paths,
                                       alternatives),
                safety=(bce*known).sum()/known.sum().clamp_min(1),
                quality=((heads[..., 4:8]-quality).square().mean(-1)*complete).sum()/complete.sum().clamp_min(1),
                value=value, preference=preference)
    if real is not None:
        terms["world"] = forecast_loss(model, real)
        if not short:
            terms["world"] = .95*terms["world"]+.05*forecast_loss(model, city)
    return terms


def anchor_targets(city):
    """Measured outcomes in the source lane frame, kept separate from model inputs."""
    ref = city["corridor"]
    along, lateral = motion_model.project(ref, city["actual_xy"])
    route = motion_model.route_efficiency(city, along, lateral, motion_model.station(ref, along))
    step = torch.diff(city["actual_xy"][..., :30, :], dim=-2,
                      prepend=torch.zeros_like(city["actual_xy"][..., :1, :]))
    cap = motion_model.interpolate(ref[..., 15], motion_model.station(ref, along[..., :30]))
    efficiency = step.norm(dim=-1).sum(-1)/(cap.sum(-1)*motion_model.CFG.dt).clamp_min(.1)
    end_speed = (city["actual_xy"][..., -1, :]-city["actual_xy"][..., -2, :]).norm(dim=-1)/motion_model.CFG.dt
    room = city["corridor_meta"][:, :1]-along[..., -1]-motion_model.scorer.EGO_FRONT_M
    tail = end_speed.square()/(2*motion_model.CFG.stop_decel) > room
    drivable = (city["measured"] <= .05) & ~(tail & city["completed"])
    overspeed = (city["distance"]-city["allowed_m"]).relu()
    safety = torch.stack((city["collisions"] == 0, drivable,
                          city["red"] == 0, (-.2*overspeed).exp()), -1).float()
    f = city["features"].clone()
    f[..., 10:14] = city["ride"]
    q = policy_model.physical_quality(f, route, city["emergencies"] > 0)
    need = policy_model.required_exit(city["corridor_meta"])
    entry = city["entered"] & need
    quality = torch.stack((route, q[..., 1], efficiency.clamp(0., 1.), q[..., 3], entry.float()), -1)
    # A missed entry still teaches longitudinal progress. Compare safe branches
    # by utility and teach each observed violation separately.
    utility = policy_model.AnchorScorer.utility(quality, need)
    target = (.1+.9*utility)*safety.prod(-1)
    return safety, quality, target


def anchor_loss(scorer, inputs, labels, complete, weights):
    safety, quality, target = labels
    heads, scores = scorer(inputs)
    known = complete[..., None] | (safety == 0)
    bce = F.binary_cross_entropy(heads[..., :4], safety, reduction="none")
    observed = complete | (safety[..., :3] == 0).any(-1)
    pairs = (observed[:, :, None] & observed[:, None, :]).triu(1)
    error = scores-target
    gap = error[:, :, None]-error[:, None, :]
    rank = F.smooth_l1_loss(gap, torch.zeros_like(gap), beta=.1, reduction="none")

    def average(loss, mask):
        per_scene = (loss*mask).flatten(1).sum(-1)/mask.flatten(1).sum(-1).clamp_min(1)
        return (per_scene*weights).sum()

    return dict(safety=average(bce, known),
                quality=average((heads[..., 4:]-quality).square().mean(-1), complete),
                preference=average(rank, pairs))


def anchor_balance(meta):
    """Allocate equal total training weight to left and right requests."""
    side = meta[:, 5].sign()*policy_model.required_exit(meta).squeeze(1)
    counts = torch.stack([(side == k).sum() for k in (-1, 1)])
    if not counts.all():
        raise ValueError("Both exit directions are required")
    ratio = counts.sum()/(2*counts)
    return torch.where(side < 0, ratio[0], torch.where(side > 0, ratio[1], 1.))/len(side)


def branch_return(city):
    """Eight-second preference labels. Never substitute a short rollout for GPS completion."""
    _, q, _ = anchor_targets(city)
    valid = city["prev_valid"][:, None, :4]
    err = (city["actual_xy"][:, :, 4:20:5]-city["prev_plan"][:, None, :4, :2]).norm(dim=-1)
    continuity = (err*valid).sum(-1)/valid.sum(-1).clamp_min(1)
    end = city["arrived"].float()
    complete = city["completed"].float()
    motion = .45*q[..., 0]+.30*q[..., 2]+.25*q[..., 4]
    # All costs are additive. A single violation cannot erase the preference
    # for clearing a junction or for causing less braking in following traffic.
    edge = (city["measured"]-.05).relu()
    return (end + complete*motion - (1-complete)*(1-end)
            - 3*city["collisions"] - 2*city["red"] - .4*city["hard_brakes"]
            - .5*torch.log1p(edge/.05) - .10*city["jerk_p95"]
            - .15*continuity - .2*city["emergencies"]
            - .1*(city["distance"]-city["allowed_m"]).relu()).float()


def fit_preferences(args, state, model, city):
    reward = branch_return(city)
    centered = reward-reward.mean(1, keepdim=True)
    advantage = centered/reward.std(1, keepdim=True, correction=0).clamp_min(.2)
    prior = city["prior"].float().clamp_min(1e-12).log()
    reference = prior.log_softmax(-1)
    targets = (reference+advantage).softmax(-1)
    model.preference = policy_model.TrafficPreference()
    model.preference.interaction_only = args.interaction_only
    opt = torch.optim.AdamW(model.preference.parameters(), lr=args.lr)
    args.out.mkdir(parents=True, exist_ok=False)
    best = float("inf")
    chosen = None
    for step in range(args.steps+1):
        shift, value = model.preference(city["features"], city["paths"], city["prev_plan"], city["prev_valid"])
        policy = (prior+shift).log_softmax(-1)
        kl = ((policy-reference)*policy.exp()).sum(-1).mean()
        preference = F.kl_div(policy, targets, reduction="batchmean")
        critic = F.smooth_l1_loss(value, reward)
        loss = preference + .25*critic + kl
        if step > 0 and kl.item() <= .03 and loss.item() < best:
            best = loss.item()
            chosen = {k: v.detach().clone() for k,v in model.preference.state_dict().items()}
            stats = dict(step=step, kl=kl.item(), preference=preference.item(), value=critic.item())
        if step == 0:
            print("initial", len(reward), preference.item(), critic.item())
        if step == args.steps:
            break
        opt.zero_grad(set_to_none=True)
        loss.backward()
        opt.step()
    if chosen is None:
        raise RuntimeError("No traffic update within the mean group KL budget")
    model.preference.load_state_dict(chosen)
    print("selected", stats)
    state.update(architecture=model.architecture, training_commit=training_commit(), model=model.state_dict(), stage="preference", steps=stats["step"], seed=args.seed,
                 traffic_fit=stats, interaction_only=args.interaction_only)
    torch.save(state, args.out/"best.pt")


def fit_anchors(args):
    """Freeze the deployed generator. Only train the scorer on its own verified paths."""
    from .branch_collect import TRAIN
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    with args.resume.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()[:12]
        stream.seek(0)
        state = torch.load(stream, weights_only=True, map_location="cpu")
    model = policy_model.PolicyModel.from_checkpoint(state)
    if not isinstance(model.proposal, policy_model.IntentProposal) or not model.short_horizon:
        raise ValueError("Expected an empty-road intent proposal")
    fields = ("corridor", "corridor_meta", "paths", "features", "actual_xy", "allowed_m", "distance",
              "measured", "collisions", "red", "ride", "emergencies", "entered", "completed")
    if args.stage == "preference":
        fields += ("prev_plan", "prev_valid", "hard_brakes", "prior", "arrived", "jerk_p95")
    rows = []
    for path in sorted(f for folder in [args.city, *args.additional] for f in folder.glob("train-*.npz")):
        with np.load(path) as z:
            if str(z["strip"]) not in TRAIN or str(z["checkpoint"]) != digest:
                raise ValueError(f"Wrong training split or proposal in {path}")
            rows.append({k: torch.from_numpy(z[k]) for k in fields})
    if not rows:
        raise ValueError("No on-policy training branches")
    city = {k: torch.stack([row[k] for row in rows]) for k in fields}
    if args.stage == "preference":
        return fit_preferences(args, state, model, city)
    complete = city["completed"]
    weights = anchor_balance(city["corridor_meta"])
    # DAgger visits may continue an already calibrated scorer. A legacy
    # teacher-query head has no compatible outcome calibration.
    if not isinstance(model.scorer, policy_model.AnchorScorer) or model.scorer.safety_bias is None:
        model.scorer = policy_model.AnchorScorer()
    inputs = model.scorer.inputs(city, city["paths"], city["features"])
    labels = anchor_targets(city)
    opt = torch.optim.AdamW(model.scorer.parameters(), lr=args.lr)
    args.out.mkdir(parents=True, exist_ok=False)
    for step in range(args.steps):
        losses = anchor_loss(model.scorer, inputs, labels, complete, weights)
        opt.zero_grad(set_to_none=True)
        sum(losses.values()).backward()
        opt.step()
        if step == 0 or step+1 == args.steps:
            print(len(rows), step+1, {k: float(v.detach()) for k,v in losses.items()})
    state.update(architecture=model.architecture, training_commit=training_commit(), model=model.state_dict(), stage="on-policy", steps=args.steps, seed=args.seed,
                 proposal_checkpoint=digest)
    torch.save(state, args.out/"last.pt")


def load(files, role=None, *, short=False):
    fields = [*SHAPES, "truth", "valid", "condition"]
    if role and short:
        from .branch_collect import TRAIN, VAL
        fields = [*SHAPES, "expert"]
    if role:
        from .splits import check_split
        if not short:
            fields.extend(("returns", "return_valid"))
        fields.extend(("controls", "passed", "distance", "measured",
                       "collisions", "red", "emergencies", "completed"))
    rows = []
    for path in files:
        with np.load(path) as f:
            if role:
                if short:
                    if str(f["strip"]) not in (TRAIN if role == "train" else VAL):
                        raise ValueError("Wrong empty-road split")
                    if (f["expert"] & ~f["passed"]).any() or f["agents"][:, -1, 6].any():
                        raise ValueError("Expected verified empty-road demonstrations")
                else:
                    check_split(role, str(f["strip"]))
            sample = {k: torch.from_numpy(np.asarray(f[k])) for k in fields}
            if role and short:
                sample["exit_scene"] = torch.tensor(str(f["bucket"]) == "exit")
                sample["entered"] = (torch.from_numpy(f["entered"]) if sample["exit_scene"]
                                     else torch.ones_like(sample["passed"]))
            rows.append(sample)
    if not rows:
        raise ValueError("학습 가능한 장면이 없습니다.")
    return {k: (torch.stack if role else torch.cat)([r[k] for r in rows]) for k in rows[0]}


def batch(data, i):
    return {k: x[i].cuda() for k, x in data.items()}


def parameter_groups(model):
    groups = dict(encoder=model.encoder, world=model.world, proposal=model.proposal,
                  scorer=model.scorer, value_head=model.scorer.value_head)
    return {name: [p for k, p in m.named_parameters() if not k.startswith("value_head.")]
            for name, m in groups.items()}


def gradients(model):
    return {k: float(torch.stack([p.grad.norm() for p in group if p.grad is not None]).norm())
            for k, group in parameter_groups(model).items() if any(p.grad is not None for p in group)}


@torch.inference_mode()
def validate(model, data, size):
    model.eval()
    totals = torch.zeros(3, device="cuda")
    for i in range(0, len(data["truth"]), size):
        nll, brier, count = forecast_terms(model, batch(data, slice(i, i+size)), conditional=False)
        totals += torch.stack((nll[0], brier[0], count))
    if totals[2] == 0:
        raise ValueError("홀드아웃에 유효한 주변차가 없습니다.")
    return dict(holdout_nll=float(totals[0]/totals[2]), holdout_brier=float(totals[1]/totals[2]))


@torch.inference_mode()
def validate_city(model, data, size):
    model.eval()
    totals = {}
    n = len(data["passed"])
    for i in range(0, n, size):
        x = batch(data, slice(i, i+size))
        terms = losses(model, None, x)
        terms["planner"] = planner_loss(terms)
        for key, loss in terms.items():
            totals[key] = totals.get(key, 0.) + loss*len(x["passed"])
    return {"val_"+k: float(v/n) for k, v in totals.items()}


@torch.no_grad()
def initialize_controls(proposal, city, seed):
    """Fit local control sensitivity off the centreline using only training roads."""
    from .branch_teacher import route_seeds

    rng = np.random.default_rng(seed)
    n = len(city["passed"])
    # Also teach recovery. Teacher-labelled perturbations initialize the layer only,
    # never enter verified plant outcomes or validation metrics.
    inputs, targets = [], []
    for i in range(n):
        if not city["expert"][i, 0]:
            continue
        scene = {k: city[k][i].numpy() for k in SHAPES}
        for perturb in range(5):
            c = scene["corridor"].copy()
            h = scene["ego_hist"].copy()
            if perturb:
                a = rng.uniform(-.09, .09)
                rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
                c[:, :2] = c[:, :2] @ rot
                c[:, 2:4] = c[:, 2:4] @ rot
                c[:, 1] += rng.uniform(-1., 1.)
                h[-1, 6] += rng.uniform(-.09, .09)
                limit = rng.uniform(5, 25)
                c[:, 15] = np.minimum(c[:, 15], limit)
                h[-1, 3] = rng.uniform(0, 1.3*limit)
            obs = dict(scene, corridor=c, ego_hist=h)
            u = route_seeds(obs)[0] if perturb else city["controls"][i, 0].numpy()
            inputs.append((c, h, obs["corridor_meta"]))
            targets.append(u)
    obs = {k: torch.from_numpy(np.stack(x)) for k, x in zip(("corridor", "ego_hist", "corridor_meta"), zip(*inputs))}
    x = proposal.lateral_features(obs).double()
    # Project rates to the same linear knot interpolation used at deployment.
    interp = F.interpolate(torch.eye(policy_model.T, dtype=torch.double)[None], size=80,
                           mode="linear", align_corners=False)[0].T
    u = torch.from_numpy(np.stack(targets)).double()
    rate = u[..., 0]/policy_model.P.STEER_RATE_MAX
    accel = u[..., 1]
    gas = accel / torch.where(accel >= 0, policy_model.CFG.accel_max, -policy_model.CFG.accel_min)
    gas = gas.clamp(-.98, .98).atanh()
    z = proposal.speed_features(obs).double()
    proposal.enable_local_accel()
    target = gas @ torch.linalg.pinv(interp).T
    proposal.local_accel.weight.copy_(torch.linalg.solve(
        z.T@z+.01*torch.eye(z.shape[1], dtype=z.dtype), z.T@target).T)
    hold = round(policy_model.CFG.steer_delay_s/policy_model.CFG.dt)
    interp[:hold] = 0.
    rate[:, :hold] = 0.
    knots = rate.cumsum(1) @ torch.linalg.pinv(interp.cumsum(0)).T
    proposal.enable_local_steering()
    ridge = torch.eye(x.shape[1], dtype=x.dtype)
    proposal.local_steering.weight.copy_(torch.linalg.solve(x.T@x+ridge, x.T@knots).T)


@torch.no_grad()
def initialize_modes(proposal, city):
    """Fit the signed per-metre lane response from verified training transitions."""
    gap = city["corridor_meta"][:, 5]
    adjacent = city["corridor"][:, 30, 8:10]
    offset = torch.where(gap < 0, adjacent[:, 0], adjacent[:, 1])
    scene, query = torch.where(city["expert"] & city["exit_scene"][:, None])
    basis = proposal.speed_basis(city)[scene]*offset[scene, None]
    base = proposal.local_steering(proposal.lateral_features(city))[scene]
    rate = city["controls"][scene, query, :, 0]/policy_model.P.STEER_RATE_MAX
    interp = F.interpolate(torch.eye(policy_model.T)[None], size=80, mode="linear", align_corners=False)[0].T
    # Fit integrated wheel angles, as in the local controller initialization.
    hold = round(policy_model.CFG.steer_delay_s/policy_model.CFG.dt)
    interp[:hold] = 0.
    rate[:, :hold] = 0.
    target = rate.cumsum(1) @ torch.linalg.pinv(interp.cumsum(0)).T
    proposal.enable_modes()
    proposal.lane_response.copy_(torch.linalg.lstsq(basis, target-base).solution)


def fit(args):
    torch.manual_seed(args.seed)
    torch.set_num_threads(1)
    joint = args.stage == "joint"
    if joint:
        city, val = (load(sorted(args.city.glob(role+"-*.npz")), role, short=args.short) for role in ("train", "val"))
    train = sorted((args.real/"train").glob("*.npz"))
    # Early stopping for pretraining uses the last training drive only.
    monitor = sorted((args.real/"holdout").glob("*.npz")) if joint else [train.pop()]
    real, holdout = load(train), load(monitor)
    if args.resume:
        state = torch.load(args.resume, map_location="cpu", weights_only=True)
        if not state.get("motion_version"):
            raise ValueError("현재 속도 기준으로 학습한 World 체크포인트가 필요합니다.")
        model = policy_model.PolicyModel.from_checkpoint(state)
        if isinstance(model.scorer, policy_model.AnchorScorer):
            raise ValueError("Use --stage on-policy with branches from this checkpoint")
        model.world.temperature.fill_(1.)
    else:
        model = policy_model.PolicyModel()
    if args.anchors and not isinstance(model.proposal, policy_model.IntentProposal):
        model.proposal = policy_model.IntentProposal()
    anchored = isinstance(model.proposal, policy_model.IntentProposal)
    if joint and args.short and not anchored and model.proposal.local_steering is None:
        initialize_controls(model.proposal, city, args.seed)
    if args.modes and anchored:
        raise ValueError("--modes requires a free-knot checkpoint")
    if args.modes:
        initialize_modes(model.proposal, city)
    model.cuda()
    groups = parameter_groups(model)
    if not joint:
        groups = {k: groups[k] for k in ("encoder", "world")}
    if joint and args.short:
        model.short_horizon = True
        model.scorer.value_weight.fill_(0.)
        if not anchored:
            groups.pop("value_head")
            model.scorer.value_head.requires_grad_(False)
    if joint and args.resume:
        if state["stage"] == "world" and not anchored:
            # The pretraining stage did not optimize the randomly initialized action head.
            torch.nn.init.normal_(model.proposal.actions.weight, std=.003)
            torch.nn.init.zeros_(model.proposal.actions.bias)
        route = list(model.encoder.route.parameters()) + list(model.encoder.global_attention.parameters())
        ids = {id(p) for p in route}
        groups["encoder"] = [p for p in groups["encoder"] if id(p) not in ids]
        groups["route"] = route
    rates = {"encoder": .01, "world": .01, "route": .2} if joint and args.resume else {}
    opt = torch.optim.AdamW([dict(params=params, lr=args.lr*rates.get(k, 1.))
                             for k, params in groups.items()])
    shortlist = []
    args.out.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    steps, best = 0, float("inf")
    size = args.batch or (4 if joint else 32)
    n = len(real["truth"])
    per_epoch = (n+size-1)//size
    epochs = (args.steps+per_epoch-1)//per_epoch if joint else args.epochs
    with (args.out/"loss.jsonl").open("x") as log:
        def record(row):
            row.update(step=steps, seconds=time.perf_counter()-start)
            print(json.dumps(row, allow_nan=False), file=log, flush=True)

        def checkpoint(name):
            torch.save(dict(architecture=model.architecture, training_commit=training_commit(), motion_version=2, model=model.state_dict(),
                            stage=args.stage, steps=steps, seed=args.seed, milestone=1 if joint and args.short else None,
                            monitor="holdout" if joint else "train-last"), args.out/name)

        initial = validate(model, holdout, 32)
        baseline = initial["holdout_nll"]
        if joint:
            initial.update(validate_city(model, val, size))
        record(dict(epoch=0, **initial))
        for epoch in range(1, epochs+1):
            for idx in torch.randperm(n).split(size):
                model.train()
                opt.zero_grad(set_to_none=True)
                x = batch(real, idx)
                if joint:
                    terms = losses(model, x, batch(city, torch.randint(len(city["passed"]), (len(idx),))))
                    total = .1*terms["world"] + planner_loss(terms)
                else:
                    nll, brier, count = forecast_terms(model, x)
                    terms = dict(prior_nll=nll[-1]/count.clamp_min(1), conditional_nll=nll[0]/count.clamp_min(1))
                    total = (nll+.1*brier).mean()/count.clamp_min(1)
                total.backward()
                norms = {k: torch.nn.utils.clip_grad_norm_(group, 1., error_if_nonfinite=True)
                         for k, group in groups.items()}
                opt.step()
                steps += 1
                last_step = joint and steps == args.steps
                evaluate = last_step or (steps % 50 == 0 if joint else steps % per_epoch == 0)
                if steps == 1 or steps % 10 == 0 or evaluate:
                    raw = {k: float(x) for k, x in norms.items()}
                    clipped = {k: min(x, 1.) for k, x in raw.items()}
                    denominator = max(sum(clipped.values()), 1e-12)
                    row = dict(epoch=epoch, norm=sum(x*x for x in raw.values())**.5, gradients=raw,
                               grad_share={k: x/denominator for k, x in clipped.items()},
                               **{k: float(x.detach()) for k, x in terms.items()})
                    if evaluate:
                        row.update(validate(model, holdout, 32))
                        if joint:
                            row.update(validate_city(model, val, size))
                        metric = selection(row, baseline) if joint else row["holdout_nll"]
                        if metric < best:
                            best = metric
                            checkpoint("best.pt")
                        if joint and np.isfinite(metric) and (len(shortlist) < 3 or metric < max(shortlist)[0]):
                            name = f"candidate-{steps}.pt"
                            checkpoint(name)
                            shortlist.append((metric, name))
                            if len(shortlist) > 3:
                                worst = max(shortlist)
                                shortlist.remove(worst)
                                (args.out/worst[1]).unlink()
                    record(row)
                if last_step:
                    break
        checkpoint("last.pt")
    if not np.isfinite(best):
        raise RuntimeError("No checkpoint within the prior NLL budget")
    print(args.stage, steps, "best planner" if joint else "best prior NLL", best, "seconds", time.perf_counter()-start)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--stage", choices=("world", "joint", "on-policy", "preference"), required=True)
    p.add_argument("--additional", type=Path, action="append", default=[])
    p.add_argument("--interaction-only", action="store_true", help="scale updates by predicted gap risk")
    p.add_argument("--real", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--city", type=Path)
    p.add_argument("--short", action="store_true", help="8 s teacher without terminal returns")
    proposal = p.add_mutually_exclusive_group()
    proposal.add_argument("--anchors", action="store_true", help="coupled intent decoder with bounded residuals")
    proposal.add_argument("--modes", action="store_true", help="learn adjacent-lane and braking alternatives")
    p.add_argument("--resume", type=Path)
    p.add_argument("--epochs", type=int, default=16)
    p.add_argument("--steps", type=int, default=100)
    p.add_argument("--batch", type=int)
    p.add_argument("--seed", type=int, default=421)
    p.add_argument("--lr", type=float, default=1e-4)
    args = p.parse_args()
    if args.stage in ("on-policy", "preference"):
        if not args.city or not args.resume or args.steps <= 0:
            p.error(f"--stage {args.stage} requires --city, --resume and positive --steps")
        fit_anchors(args)
        raise SystemExit(0)
    if not args.real:
        p.error("--real is required for World training")
    if args.stage == "joint" and not args.city:
        p.error("--stage joint requires --city")
    if args.anchors and args.stage != "joint":
        p.error("--anchors requires joint training")
    if args.modes and not (args.stage == "joint" and args.short):
        p.error("--modes requires --stage joint --short")
    fit(args)
