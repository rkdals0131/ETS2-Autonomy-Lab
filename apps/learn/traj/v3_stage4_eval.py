"""Dev-only comparison of factual branches, frozen student proposals and driving policies."""
import argparse
from collections import deque
import gzip
import json
from pathlib import Path
import shutil

import numpy as np
import torch

from . import v3_stage3_eval as raw, v3_stage4_train as tr
from .v3_road_data import safety_legal, decision_metrics, summarize_decisions
from .v3_driver import V3Driver
from . import v3_stage3_probes as previous, scorer
from .v3 import footprints, interactions, project, station, take, terminal_features

ROOT = tr.ROOT
BEST = ROOT/"r0_s4/best.pt"


def auc(label, score):
    """Mann-Whitney with half credit for ties, including the constant Stage 3 court."""
    positive = score[label]
    negative = np.sort(score[~label])
    if not len(positive) or not len(negative):
        return None
    lo = np.searchsorted(negative, positive, side="left")
    hi = np.searchsorted(negative, positive, side="right")
    return float((lo+hi).mean()/(2*len(negative)))


def noncol_metrics(pred, true, court, target, label):
    """cf_labels reserves zero exclusively for C++ contacts, even after the cut-in cap."""
    keep = label > 0
    x, y = pred[keep], true[keep]
    return dict(noncol_n=len(x),
                noncol_induced_r=float(np.corrcoef(x, y)[0, 1]) if len(x) and x.std() and y.std() else None,
                noncol_courtesy_mae=float(np.abs(court[keep]-target[keep]).mean()) if len(x) else None,
                noncol_courtesy_brier=float(np.square(court[keep]-target[keep]).mean()) if len(x) else None,
                noncol_low_auc=auc(target[keep] < .8, -court[keep]))


@torch.inference_mode()
def evaluate_cf(net, data):
    net.eval()
    rows, picks = [], []
    totals = torch.zeros(6, dtype=torch.float64, device="cuda")
    for x in tr.s3.validation_batches(data):
        with torch.autocast("cuda", dtype=torch.bfloat16):
            _, _, mean, induced, _, _, heads, scores = tr.cf_forward(net, x)
        use, y = x["present"], x["labels"]
        i = scores.masked_fill(~use, -torch.inf).argmax(1)
        picks.append(y[torch.arange(len(i), device=i.device), i].cpu().numpy())
        rows.append(torch.stack((induced, x["induced_decel"], heads[..., 6], y[..., 6],
                                 heads[..., 0], y[..., 0]), -1)[use].cpu().numpy())
        # Evaluation covers the six actual candidates, excluding training-only null contrasts.
        diff, valid, reactive = tr.pair_errors(mean[:, :-1], x["wm_truth"],
                                               x["wm_valid"] & use[..., None, None], x["induced_decel"])
        err = diff.abs().mean(-1)
        for j, mask in enumerate((valid, valid & reactive[..., None, None])):
            totals[2*j] += (err*mask).sum()
            totals[2*j+1] += mask.sum()
        ij = torch.triu_indices(use.size(1), use.size(1), 1, device=i.device)
        pairs = use[:, ij[0]] & use[:, ij[1]]
        totals[4] += pairs.sum()
        totals[5] += (reactive & pairs).sum()
    pred, true, court, target, safe, label = np.concatenate(rows).T
    picked = np.concatenate(picks)
    mild = (label > 0) & (target == 1.)
    a, n, b, m, pairs, reactive = totals.tolist()
    return dict(scenes=len(picked), pairs=int(pairs), responsive=int(reactive),
                mild_n=int(mild.sum()), mild_mean=float(court[mild].mean()) if mild.any() else None,
                cf_pos_mae=a/n, responsive_mae=b/m, induced_mae=float(np.abs(pred-true).mean()),
                induced_r=float(np.corrcoef(pred, true)[0, 1]) if pred.std() else None,
                courtesy_mae=float(np.abs(court-target).mean()), low_auc=auc(target < .8, -court),
                courtesy_brier=float(np.square(court-target).mean()),
                collision_auc=auc(label == 0, -safe), safety_legal=float(safety_legal(picked).mean()),
                noncollision=float((picked[:, 0] > 0).mean()), collisions=int((picked[:, 0] == 0).sum()),
                **noncol_metrics(pred, true, court, target, label))


def validation(net, dev, c7):
    return dict(c7_val=tr.s3.evaluate(net, c7, True), dev_cf=evaluate_cf(net, dev),
                dev_traffic=tr.s3.evaluate(net, tr.s3.CACHE_ROOT/"dev"),
                dev_empty=tr.s3.evaluate(net, tr.s3.CACHE/"dev"))


def baseline():
    net, _ = tr.s3.initialize(tr.PARENT)
    result = validation(net, tr.cf_data("dev"), tr.recordings("val"))
    tr.save(ROOT/"baseline.json", result)
    print(result, flush=True)


def cf_frames():
    for row in json.loads((tr.CF/"dev.json").read_text())["runs"]:
        tr.check_split("dev", row["strip"], row["name"])
        history = deque(maxlen=21)
        plan = None
        with gzip.open(tr.CF/"dev"/row["name"]/"policy_scenes.jsonl.gz", "rt") as stream:
            for line in stream:
                record = json.loads(line)
                scene, answer = record["scene"], record["answer"]
                if "branches" in answer:
                    obs, _ = raw.observe(scene, history, plan)
                    prior = None
                    if plan:
                        old, path = plan
                        path = np.asarray(path)
                        xy = np.column_stack([np.interp(np.arange(1, 81)*.1, path[:, 0], col)
                                              for col in path[:, 1:3].T])
                        prior = old["t"], raw.road.to_world(old["pose"], xy)
                    yield scene, obs, prior
                history.append(scene)
                plan = scene, answer["traj"]


@torch.inference_mode()
def student_replay(checkpoints):
    """Share scene decoding across epochs. Each student ranks only its own 16 proposals."""
    drivers = {}
    for e, checkpoint in checkpoints.items():
        drivers[e] = V3Driver(checkpoint)
        drivers[e].capture()
    decoder = raw.teacher.CoupledDecoder()
    results = {e: {} for e in drivers}
    for role, frames in (("traffic", raw.frames(True, 20)), ("empty", raw.frames(False, 20)), ("cf", cf_frames())):
        decisions = {e: [] for e in drivers}
        collisions = dict.fromkeys(drivers, 0)
        for scene, obs, prior in frames:
            world = raw.teacher.observe(decoder, scene)
            for e, driver in drivers.items():
                choice, _, _, _, controls = driver.infer(obs)
                labels = raw.teacher.evaluate(decoder, scene, world, controls, prior)
                decisions[e].append(decision_metrics(labels.safety, labels.score, choice))
                collisions[e] += int(labels.safety[choice, 0] == 0)
        for e in drivers:
            results[e][role] = dict(**summarize_decisions(decisions[e]), collisions=collisions[e])
        print(role, collisions, flush=True)
    return results


def select_epoch():
    run = BEST.parent
    history = json.loads((run/"history.json").read_text())
    eligible = {r["epoch"]: r for r in history if r["preserves_empty"] and r["preserves_c7"]}
    pending = {e: run/f"epoch-{e}.pt" for e in eligible if not (run/f"replay-{e}.json").exists()}
    if pending:
        for e, result in student_replay(pending).items():
            tr.save(run/f"replay-{e}.json", result)
    parent = json.loads((ROOT.parent/"parent-replay.json").read_text())
    parent_count = sum(p["collisions"] for p in parent.values())
    candidates, ranked = {}, {}
    dev = tr.cf_data("dev")
    for e, row in eligible.items():
        r = json.loads((run/f"replay-{e}.json").read_text())
        total = sum(p["collisions"] for p in r.values())
        candidates[e] = dict(r, total=total, within_parent=total <= parent_count)
        if raw.replay_key(r) is None:
            continue
        traffic = (r["cf"], r["traffic"])
        regret = sum(p["n"]*p["mean_regret"] for p in traffic)/sum(p["n"] for p in traffic)
        cf = row["dev_cf"]
        if "noncol_courtesy_brier" not in cf:
            net, _ = tr.s3.initialize(run/f"epoch-{e}.pt")
            cf = evaluate_cf(net, dev)
        score = (-.02*sum(p["collisions"] for p in traffic)-4.*regret+cf["noncollision"]
                 +.5*cf["noncol_induced_r"]+.5*cf["noncol_low_auc"]-1.5*cf["noncol_courtesy_brier"])
        ranked[e] = score
        candidates[e]["dev_cf"] = cf
        candidates[e].update(score=score, mean_regret_weighted=regret, dev_cf_collisions=cf["collisions"])
    selected = max(ranked, key=ranked.get) if ranked else None
    tr.save(run/"epoch-selection.json", dict(selected=selected, replay=candidates, keys=ranked))
    if selected is None:
        raise RuntimeError("No eligible epoch passed student RAW replay")
    shutil.copyfile(run/f"epoch-{selected}.pt", BEST)
    tr.save(ROOT/"selected.json", dict(epoch=selected, checkpoint=str(BEST)))
    print("selected", selected, flush=True)


def plans():
    # Reuse the exact v1 pairing, including the raw simulator arguments and seeds.
    for group in ("empty-raw", "traffic-raw", "traffic-hybrid"):
        rows = json.loads((ROOT.parent/f"{group}.json").read_text())["runs"]
        for row in rows:
            tr.check_split("dev", row["strip"], *row["args"])
            row["model"] = str(BEST.resolve())
        tr.save(ROOT/f"{group}.json", dict(runs=rows))


class Frozen:
    """One observation, one proposal set and a fixed unconditional World query."""
    def __init__(self, driver, obs):
        self.net = driver.net
        self.o = previous.tensors(obs)
        self.enc = self.net.encoder(self.o)
        out = self.out = driver.diagnostics(obs)
        self.k = int(out["choice"])
        self.paths = out["paths"][:, :, 4::5]
        self.speed = self.paths[0, :, :8, 3].mean(-1)
        self.ids = out["ids"]
        self.agents = self.o["agents"][0, self.ids[0], -1]
        self.active = out["active"]
        self.boxes = footprints(self.paths, self.o["rig_bodies"])
        # The public driver drops the last query. Recover it without using a conditional
        # candidate in its place, since velocity interventions depend on the null speed.
        p = self.paths[..., :4]
        present = torch.arange(p.size(1)+1, device=p.device)[None] < p.size(1)
        future, logits, _ = self.net.world(self.o, self.enc, self.ids, torch.cat((p, p[:, :1]), 1), present)
        self.future = torch.cat((out["future"], future[:, -1:]), 1)
        self.logits = torch.cat((out["logits"], logits[:, -1:]), 1)

    def rescore(self, future, active=None, attr=None):
        o = self.o if attr is None else dict(self.o, agent_attr=attr)
        world = future, self.logits, self.active if active is None else active
        terms = interactions(o, self.ids, *self.boxes, world, self.paths)
        f = torch.cat((torch.stack(terms[:5], -1), self.out["features"][..., 5:16],
                       torch.stack(terms[5:], -1)), -1)
        heads, scores = self.net.scorer(self.out["paths"], self.out["controls"][..., 1], self.enc, f,
                                       terminal=terminal_features(o, self.out["paths"]))
        return int(scores.argmax(1)), heads[0], f[0], scores[0]


def road_probes(driver):
    decoder = raw.teacher.CoupledDecoder()
    rows = []
    for scene, obs, prior in raw.frames(True, 10):
        if not scene["objects"] or scene["ego"]["v"] < 3:
            continue
        f = Frozen(driver, obs)
        k = f.k
        plan = f.paths[0, k]
        if f.out["features"][0, k, 0] > .05 or not f.active.any() or plan[7, 0] < 12:
            continue
        controls = f.out["controls"][0, k:k+1].cpu().numpy()
        w = raw.teacher.observe(decoder, scene)
        if not safety_legal(raw.teacher.evaluate(decoder, scene, w, controls, prior).safety)[0]:
            continue
        along, d = project(f.o["corridor"], f.agents[None, :, :2])
        attr = f.o["agent_attr"][0, f.ids[0]]
        width = (scorer.EGO_WIDTH_M+attr[:, 1])/2
        lead = f.active[0] & (along[0] > scorer.EGO_FRONT_M) & (d[0].abs() < width) & (f.agents[:, 2] > 0)
        slot = int(along[0].masked_fill(~lead, torch.inf).argmin()) if lead.any() else int(f.active[0].float().argmax())
        fut = f.future.clone()
        fut[0, :-1, slot, :, :, :2] = plan[7, :2]
        a, _, _, _ = f.rescore(fut)
        axis = torch.stack((plan[:, 2].cos(), plan[:, 2].sin()), -1)
        lateral = ((f.paths[0, a, 7, :2]-plan[7, :2])*torch.stack((-axis[7, 1], axis[7, 0]))).sum().abs()
        row = dict(t=scene["t"], original=k, obstacle=a,
                   switched=bool(a != k and (f.speed[a] < f.speed[k] or lateral > 2.)))
        if lead.any():
            gap = scorer.EGO_FRONT_M+attr[slot, 0]/2+.5*(scorer.GAP_M+scorer.GAP_S*plan[:, 3])
            fut[0, :-1, slot, :, :, :2] = plan[:, :2]+gap[:, None]*axis
            b, heads, _, _ = f.rescore(fut)
            row.update(lower=bool(heads[k, 0] < f.out["heads"][0, k, 0]), slower=bool(f.speed[b] < f.speed[k]))
        rows.append(row)
    return rows


def passing_probes(driver):
    injected, cleared = [], []
    for city in ("s42-sd-dijon", "s57-munchen"):
        teacher = raw.V2/raw.DEV_RUN
        for source, path in (("blocked", teacher/(city+"-blocked")), ("teacher", teacher/(city+"-open")),
                             ("raw", tr.s3.RUN_ROOT/"traffic-raw"/(city+"-open__raw"))):
            for scene, obs, keys in previous.observations(path/"policy_scenes.jsonl.gz"):
                if scene["t"] > (3 if source == "blocked" else 15):
                    break
                f = Frozen(driver, obs)
                k = f.k
                ref = f.o["corridor"]
                s, d = project(ref, f.paths[..., :2])
                fut = f.future.clone()
                row = dict(city=city, source=source, t=scene["t"])
                if source == "blocked":
                    for i, slot in enumerate(f.ids[0].tolist()):
                        if slot < len(keys) and keys[slot] in ("900002", "900003", "900004"):
                            fut[0, :-1, i, :, :, :2] += 500.
                    a = f.rescore(fut)[0]
                    cleared.append(dict(row, open_d=float(d[0, a, -1]), blocked_d=float(d[0, k, -1])))
                    continue
                free = (~f.active[0]).nonzero().flatten()
                if d[0, k, -1] <= 2.5 or not len(free) or "900001" not in keys:
                    continue
                slot = 1 if not f.active[0, 1] else int(free[0])
                at = take(ref, station(ref, s[:, k]).round().long())[0]
                if not (at[:, 8] > 0).all():
                    continue
                attr, active = f.o["agent_attr"].clone(), f.active.clone()
                attr[0, f.ids[0, slot]] = attr[0, keys.index("900001")]
                active[0, slot] = True
                normal = torch.stack((-at[:, 3], at[:, 2]), -1)
                # Newly added parallel actor coasts identically in the null branch.
                fut[0, :, slot, :, :, :2] = at[:, :2]+at[:, 8:9]*normal
                fut[0, :, slot, :, :, 2:4] = at[:, 2:4]*f.paths[0, k, :, 3:4]
                b = f.rescore(fut, active, attr)[0]
                injected.append(dict(row, original=k, blocked=b, blocked_d=float(d[0, b, -1]),
                                     switched=bool(d[0, b, -1] < 1. or f.speed[b] < f.speed[k])))
    return injected, cleared


def counterfactual_probes(driver):
    reversals, courtesy = [], []
    for index, (scene, obs, _) in enumerate(cf_frames()):
        f = Frozen(driver, obs)
        k = f.k
        feat = f.out["features"][0, k]
        if feat[1] > 0 or not f.active.any():
            continue
        prob = f.logits[0].softmax(-1)
        vel = f.future[0, ..., 2:4]
        speed = (prob[..., None]*vel.norm(dim=-1)).sum(-2)
        # 5E changes speed only. Preserve the angle of every mode, the collision
        # geometry, null branch, probabilities and all alternative candidates.
        first = speed[k, :, 0]
        target = speed[-1, :, 0]-.5*3.5
        can_brake = f.active[0] & (target > 0) & (first > target)
        if feat[4] < 3.5 and can_brake.any():
            slot = int(f.agents[:, :2].norm(dim=-1).masked_fill(~can_brake, torch.inf).argmin())
            fut = f.future.clone()
            fut[0, k, slot, :, 0, 2:4] *= target[slot]/first[slot]
            after, heads, changed, scores = f.rescore(fut)
            if changed[k, 1] == 0:
                courtesy.append(dict(index=index, original=k, after=after, actor_slot=slot,
                    induced=float(feat[4]), injected=float(changed[k, 4]),
                    drop=float(f.out["heads"][0, k, 6]-heads[k, 6]), demoted=bool(scores[k] < scores.max())))
        # 5D: a moving actor brakes on the selected plan. Find the earliest
        # crossing reachable along its heading with positive acceleration <= 3 m/s².
        plan = f.paths[0, k]
        times = torch.arange(1, 17, device=plan.device)*.5
        pos, direction, v = f.agents[:, :2], f.agents[:, 2:4], f.agents[:, 4:5]
        near = (pos.norm(dim=-1, keepdim=True) <= 60.) & f.active[0, :, None]
        # Test the actual tractor and trailer over the full 8 s horizon (v1 body probe).
        rig = f.o["rig_bodies"][0]
        centers = f.boxes[0][0, k]
        radius = rig[:, 4:6].norm(dim=-1)
        other = f.o["agent_attr"][0, f.ids[0], :2].norm(dim=-1)*.5
        extent = radius+other[:, None, None]
        moving = (plan[:, 3] > .5) & (plan[:, :2].norm(dim=-1) > scorer.EGO_FRONT_M)
        eligible = (near & (speed[k] < v) & moving)[:, :, None] & rig[:, 9].bool()
        delta = centers[None]-pos[:, None, None]
        longitudinal = (delta*direction[:, None, None]).sum(-1)
        acc = 2*(longitudinal-(v*times)[..., None])/times[:, None].square()
        acc = acc.clamp_max(3.)
        travel = (v*times)[..., None]+.5*acc*times[:, None].square()
        separation = (delta-travel[..., None]*direction[:, None, None]).norm(dim=-1)
        reachable = eligible & (separation < extent) & (acc > 0.) & (acc <= 3.) & (times[:, None] >= 1.)
        for j, slot, body in reachable.transpose(0, 1).nonzero().tolist():
            a = acc[slot, j, body]
            dist = v[slot]*times+.5*a*times.square()
            fut = f.future.clone()
            fut[0, :-1, slot, :, :, :2] = pos[slot]+dist[:, None]*direction[slot]
            fut[0, :-1, slot, :, :, 2:4] = (v[slot]+a*times)[:, None]*direction[slot]
            after, _, changed, _ = f.rescore(fut)
            if changed[k, 0] >= .99:
                break
        else:
            continue
        avoided = changed[after, 1] == 0
        reversals.append(dict(index=index, t=scene["t"], actor_slot=slot, accel=float(a), time=float(times[j]),
                              predicted=float(speed[k, slot, j]), initial=float(v[slot, 0]),
                              original=k, after=after, slower=bool(f.speed[after] < f.speed[k]),
                              avoided=bool(avoided), switched=bool(after != k and (avoided or f.speed[after] < f.speed[k]))))
    return reversals, courtesy


@torch.inference_mode()
def probes(checkpoint, name):
    driver = V3Driver(checkpoint)
    driver.capture()
    roads = road_probes(driver)
    injected, cleared = passing_probes(driver)
    reversals, courtesy = counterfactual_probes(driver)

    def rate(rows, key):
        n = sum(row[key] for row in rows)
        return dict(count=n, total=len(rows), rate=n/len(rows) if rows else None)

    leads = [r for r in roads if "lower" in r]
    paired = [dict(switched=abs(r["blocked_d"]) < 1) for r in cleared if r["open_d"] > 2.5]
    summary = dict(obstacle=rate(roads, "switched"), headway=rate(leads, "lower"), slower=rate(leads, "slower"),
                   inject=rate(injected, "switched"), clear=rate(paired, "switched"),
                   reversal=rate(reversals, "switched"), demotion=rate(courtesy, "demoted"),
                   court_drop_rate=sum(r["drop"] > 0 for r in courtesy)/len(courtesy) if courtesy else None,
                   court_drop=float(np.mean([r["drop"] for r in courtesy])) if courtesy else None)
    tr.save(ROOT/f"{name}.json", dict(summary=summary, roads=roads, injected=injected, cleared=cleared,
                                             reversal=reversals, courtesy=courtesy))
    print(name, summary, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("baseline", "select", "plans", "probes", "regression"))
    args = parser.parse_args()
    torch.set_num_threads(1)
    if args.task == "baseline":
        baseline()
    elif args.task == "select":
        select_epoch()
    elif args.task == "plans":
        plans()
    elif args.task == "probes":
        probes(BEST, "raw-probes-best")
    else:
        selected = json.loads((ROOT/"selected.json").read_text())
        if Path(selected["checkpoint"]) != BEST:
            raise ValueError("Regression requires the selected checkpoint")
        net, _ = tr.s3.initialize(BEST)
        with (ROOT/"regression.json").open("x") as stream:
            result = tr.s3.evaluate(net, tr.recordings("regression"), True)
            json.dump(result, stream, indent=2, allow_nan=False)
            print(result)
