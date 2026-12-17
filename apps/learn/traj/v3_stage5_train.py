"""Stage 5A. 실행한 계획과 같은 장면에서 갈라진 두 주행의 수익으로 가치 예측층만 학습한다."""
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

from . import v3, v3_stage3_train as s3, v3_stage4_train as s4
from . import v3_stage4_eval as study
from .v3_stage5_data import sources, checked, read
from .v3_obs import SHAPES
from .v3_road_data import safety_legal
from .v3_road_data import decision_metrics, summarize_decisions

DATA = Path("runs/v3-stage5/v2")
RUN = DATA.parent / "v3/r0_s5"
PARENT = s4.ROOT / "r0_s4/best.pt"


def model(path):
    net = v3.V3()
    v3.load_stage12_r0(net, torch.load(path, map_location="cpu", weights_only=True))
    return net.requires_grad_(False).eval().cuda()


def shards(folder, role):
    if folder.name == "returns":
        for row, _ in sources(role):
            yield folder / (checked(role, row)["name"] + ".npz")
        return
    if folder.name == "pairs":
        for case in read(folder.parents[2]/f"{role}-observed.json"):
            row = checked(role, case["row"])
            yield folder / f"{row['name']}-{case['index']}.npz"
        return
    raise ValueError(folder)


def batches(folder, role, fields, pair=False):
    for path in shards(folder, role):
        with np.load(path) as f:
            x = {k: torch.from_numpy(f[k]) for k in (*SHAPES, *fields)}
            if pair:
                x = {k: a[None] for k, a in x.items()}
                x["start"] = torch.tensor([f["kind"].item() == "start"])
        for i in range(0, len(x["agents"]), 32):
            yield {k: a[i:i+32].cuda() for k, a in x.items()}


def score_recorded(net, o, paths, controls):
    enc = net.encoder(o)
    replay, _ = v3.rollout(o, controls)
    articulated = torch.cat((paths[..., :4], replay[..., 4:]), -1)
    static = v3.physics(o, articulated, controls)
    features = s3.live_features(net, o, enc, articulated[:, :, 4::5], static)
    return net.scorer(paths, controls[..., 1], enc, features, terminal=v3.terminal_features(o, paths))


def frozen_inputs(name):
    """v2와 부모 및 종단 특징이 같다. 저장된 [h, phys_in, terminal]에서 중간 25개 열만 제외한다."""
    x = torch.load(DATA/"r0_s5"/(name+".pt"), weights_only=True, map_location="cuda")
    for key in ("x", "proposals"):
        if key in x:
            z = x[key]
            x[key] = torch.cat((z[..., :v3.D], z[..., -4:]), -1)
    return x


def ranking_loss(z, y):
    dy = y[:, 0] - y[:, 1]
    use = dy.abs() >= .10
    rank = F.softplus(-dy.sign()*(z[:, 0]-z[:, 1]))
    return (rank*use).sum()/use.sum().clamp_min(1)


def loss(head, a, b, idx):
    fit = F.binary_cross_entropy_with_logits
    reg = fit(head(a["x"][idx]).flatten(), a["y"][idx])
    j = torch.randint(len(b["y"]), (32,), device="cuda")
    z, y = head(b["x"][j]).squeeze(-1), b["y"][j]
    rank = ranking_loss(z, y)
    return reg + .25*fit(z, y) + .15*rank


@torch.no_grad()
def metrics(head, val, pairs):
    y = val["y"]
    p = head(val["x"]).flatten().sigmoid()
    delta = pairs["y"][:, 0]-pairs["y"][:, 1]
    vp = head(pairs["x"]).squeeze(-1).sigmoid()
    correct = (vp[:, 0]-vp[:, 1])*delta > 0
    significant = delta.abs() >= .15
    start = pairs["start"]
    spread = head(val["proposals"]).squeeze(-1).sigmoid().std(1, correction=0).mean()
    return dict(r=float(torch.corrcoef(torch.stack((p, y)))[0, 1]), brier=float((p-y).square().mean()),
                pair_accuracy=float(correct[significant].float().mean()), pair_n=int(significant.sum()),
                start_accuracy=float(correct[start].float().mean()), start_n=int(start.sum()),
                significant_start=float(correct[start & significant].float().mean()), spread=float(spread))


def passes(m):
    return m["r"] >= .45 and m["pair_accuracy"] >= .70 and m["start_accuracy"] >= .80 and m["spread"] > .04


@torch.no_grad()
def compare(parent, val):
    child = model(RUN/"best.pt")
    scores = []
    for x in batches(DATA/"cache/dev/returns", "dev", ()):
        scores.append(child(x, value_weight=0.)["scores"])
    old, new = val["scores"], torch.cat(scores)
    c7 = s4.recordings("val")
    p, q = (s3.evaluate(net, c7, True)["minADE4"] for net in (parent, child))
    return dict(score_error=float((old-new).abs().max()), changed=int((old.argmax(1) != new.argmax(1)).sum()),
                c7_parent=p, c7_child=q, c7_change_pct=100*(q/p-1))


@torch.inference_mode()
def student_replay():
    """같은 16개 궤적을 교사로 한 번씩 채점하고 가치 가중치별 선택을 대조한다."""
    parent = study.V3Driver(PARENT)
    child = study.V3Driver(RUN/"best.pt")
    for driver in (parent, child):
        driver.capture()
    decoder = study.raw.teacher.CoupledDecoder()
    results = {name: {} for name in ("parent", "1.0", "1.5", "2.0")}
    spreads = []
    for role, frames in (("traffic", study.raw.frames(True, 20)), ("cf", study.cf_frames()),
                         ("empty", study.raw.frames(False, 20))):
        decisions = {name: [] for name in results}
        collisions = {name: [] for name in results}
        for i, (scene, obs, prior) in enumerate(frames):
            original, _, _, _, controls = parent.infer(obs)
            out = child.diagnostics(obs)
            np.testing.assert_allclose(out["controls"][0].cpu().numpy(), controls, rtol=0, atol=1e-6)
            world = study.raw.teacher.observe(decoder, scene)
            labels = study.raw.teacher.evaluate(decoder, scene, world, controls, prior)
            h = out["heads"][0].cpu().numpy()
            legal = safety_legal(labels.safety)
            if legal.sum() >= 2:
                spreads.append(float(h[legal, 8].std()))
            choices = {"parent": original, "2.0": int(out["choice"])}
            for w in (1., 1.5):
                scores = study.raw.teacher.total_score(h[:, :4], h[:, 4:8], h[:, 8], w)
                choices[str(w)] = int(scores.argmax())
            for name, k in choices.items():
                decisions[name].append(decision_metrics(labels.safety, labels.score, k))
                if labels.safety[k, 0] == 0:
                    collisions[name].append(dict(frame=i, t=scene["t"], choice=k, parent=original,
                                                 safe_available=bool(legal.any()), values=h[:, 8].tolist(),
                                                 teacher_scores=labels.score.tolist()))
        for name in results:
            results[name][role] = dict(**summarize_decisions(decisions[name]),
                                       collisions=len(collisions[name]), cases=collisions[name])
        print(role, {w: len(rows) for w, rows in collisions.items()}, flush=True)
    return results, float(np.mean(spreads))


def train(net):
    a, b, val, pairs = map(frozen_inputs, ("a", "b", "val", "pairs"))
    head = net.scorer.value_head.requires_grad_(True)
    net.scorer.value_weight.fill_(2.)
    torch.manual_seed(42)
    opt = torch.optim.AdamW(head.parameters(), lr=.002, weight_decay=.01)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, 25)
    history, best = [], None
    for epoch in range(1, 26):
        for idx in torch.randperm(len(a["y"]), device="cuda").split(256):
            opt.zero_grad(set_to_none=True)
            loss(head, a, b, idx).backward()
            torch.nn.utils.clip_grad_norm_(head.parameters(), 1., error_if_nonfinite=True)
            opt.step()
        schedule.step()
        m = dict(epoch=epoch, **metrics(head, val, pairs))
        history.append(m)
        s4.save(RUN/"history.json", history)
        if not passes(m):
            continue
        key = -m["brier"]
        if best is None or key > best:
            print(m, flush=True)
            best = key
            torch.save(dict(model=net.state_dict(), stats=m), RUN/"best.pt")
    if best is None:
        s4.save(RUN/"gate-5a-2.json", dict(passed=False, selected=None))
        raise SystemExit("선정 기준을 충족한 에폭이 없습니다.")
    selected = min(filter(passes, history), key=lambda m: m["brier"])
    check = compare(model(PARENT), val)
    passed = passes(selected) and check["score_error"] <= 1e-6 and not check["changed"] and check["c7_change_pct"] == 0
    replay, safe_std = student_replay()
    totals = {w: sum(x["collisions"] for x in groups.values()) for w, groups in replay.items()}
    passed = passed and totals["2.0"] <= totals["parent"]
    gate = dict(selected=selected, **check, std_all=selected["spread"], std_safe=safe_std,
                replay=replay, collisions=totals, passed=passed)
    s4.save(RUN/"gate-5a-2.json", gate)
    print(gate)
    if not passed:
        raise SystemExit(1)


if __name__ == "__main__":
    torch.manual_seed(5)
    RUN.mkdir(parents=True, exist_ok=True)
    net = model(PARENT)
    train(net)
