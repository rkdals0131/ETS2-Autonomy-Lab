"""Dev-Val live contact attribution and RAW interventions with frozen proposals."""
from collections import Counter, deque
import gzip
import json

import numpy as np
import torch

from . import scorer, v3_teacher as teacher
from .v3 import footprints, interactions, project, station, take
from .v3_driver import V3Driver
from .v3_obs import observe
from .v3_road_data import safety_legal
from .v3_stage3_train import RUN_ROOT, V1, V2
from .v3_stage3_eval import frames
from .v3_traffic import DEV_RUN


def tensors(obs):
    return {k: torch.from_numpy(v)[None].cuda() for k, v in obs.items()}


def observations(path):
    past = deque(maxlen=21)
    plan = None
    with gzip.open(path) as f:
        for line in f:
            row = json.loads(line)
            sc = row["scene"]
            yield sc, *observe(sc, past, plan)
            past.append(sc)
            plan = sc, row["answer"]["traj"]


@torch.inference_mode()
def live(driver):
    path = V1/"a3-dense/dense/policy_scenes.jsonl.gz"
    decoder = teacher.CoupledDecoder()
    counts, events = Counter(), []
    safe = 0
    for j, (scene, obs, keys) in enumerate(observations(path)):
        out = driver.diagnostics(obs)
        short = out["paths"][:, :, 4::5]
        w = teacher.observe(decoder, scene)
        eligible = teacher.body_scores(scene, w, short[0, ..., :4].cpu().numpy())[0] == 1
        safe += int(eligible.sum())
        expected = out["features"][0, :, 0].cpu().numpy()
        ids = out["ids"][0].cpu().numpy()
        ctr, yaw = footprints(short, tensors(obs)["rig_bodies"])
        rig = obs["rig_bodies"]
        fut = out["future"][0].cpu().numpy().transpose(0, 3, 1, 2, 4)
        v = fut[..., 2:4]
        headings = np.where((v*v).sum(-1) > .01, np.arctan2(v[..., 1], v[..., 0]+1e-7),
                            obs["poses"][5+ids, 2][None, None, :, None])
        hit = scorer._boxes_overlap(ctr[0].cpu().numpy()[..., None, None, :], rig[:, None, None, 4:6],
                                    yaw[0].cpu().numpy()[..., None, None], fut[:, :, None, :, :, :2],
                                    obs["agent_attr"][ids, None, :2]/2, headings[:, :, None])
        hit = (hit & rig[:, None, None, 9].astype(bool)).any(2)
        prob = out["logits"][0].softmax(-1).cpu().numpy()
        masses = (hit.any(1)*prob).sum(-1)
        for k in np.flatnonzero(eligible & (expected > .05)):
            actor = masses[k].argmax()
            slot = ids[actor]
            x, y, c = obs["agents"][slot, -1, :3]
            beside = abs(y) > scorer.EGO_WIDTH_M/2 + obs["agent_attr"][slot, 1]/2
            cat = "oncoming" if c < 0 else "side/adj" if beside else "ahead" if x > 0 else "behind"
            mode = int((prob[k, actor]*hit[k, :, actor].any(0)).argmax())
            sec = (int(hit[k, :, actor, mode].argmax())+1)*.5
            bucket = "<=4s" if sec <= 4 else "4-6s" if sec <= 6 else "6.5-8s"
            counts[cat, f"m{mode}", bucket] += 1
            events.append([j, int(k), keys[slot], cat, mode, sec, float(expected[k])])
    return dict(safe=safe, flagged=len(events), counts=[[*k, v] for k, v in sorted(counts.items())],
                fields=["frame", "candidate", "id", "category", "mode", "first_s", "expected"], events=events)


def rescore(net, o, enc, out, future, active=None):
    paths = out["paths"]
    short = paths[:, :, 4::5]
    logits = out["logits"]
    world = (torch.cat((future, future[:, :1]), 1), torch.cat((logits, logits[:, :1]), 1), out["active"] if active is None else active)
    terms = interactions(o, out["ids"], *footprints(short, o["rig_bodies"]), world, short)
    f = torch.cat((torch.stack(terms[:5], -1), out["features"][..., 5:16], torch.stack(terms[5:], -1)), -1)
    heads, score = net.scorer(paths, out["controls"][..., 1], enc, f)
    return int(score.argmax(1).item()), heads[0, :, 0]


@torch.inference_mode()
def intervene(driver):
    decoder = teacher.CoupledDecoder()
    cases = []
    for scene, obs, prior in frames(True, 10):
        if not scene["objects"] or scene["ego"]["v"] < 3:
            continue
        out = driver.diagnostics(obs)
        k = int(out["choice"].item())
        if out["features"][0, k, 0] > .05 or not out["active"].any():
            continue
        w = teacher.observe(decoder, scene)
        chosen = out["controls"][0, k:k+1].cpu().numpy()
        if not safety_legal(teacher.evaluate(decoder, scene, w, chosen, prior).safety)[0]:
            continue
        o = tensors(obs)
        enc = driver.net.encoder(o)
        paths = out["paths"][0, :, 4::5]
        plan = paths[k]
        if plan[7, 0] < 12:
            continue
        # Place the same stationary obstacle at the original four-second crossing for every candidate.
        agents = o["agents"][0, out["ids"][0], -1]
        along, offset = project(o["corridor"], agents[None, :, :2])
        width = (scorer.EGO_WIDTH_M+o["agent_attr"][0, out["ids"][0], 1])/2
        lead = out["active"][0] & (along[0] > scorer.EGO_FRONT_M) & (offset[0].abs() < width) & (agents[:, 2] > 0)
        has_lead = bool(lead.any())
        slot = int(along[0].masked_fill(~lead, torch.inf).argmin()) if has_lead else int(out["active"][0].float().argmax())
        fut = out["future"].clone()
        fut[0, :, slot, :, :, :2] = plan[7, :2]
        a, _ = rescore(driver.net, o, enc, out, fut)
        # Move an actor to half the required clearance along the original trajectory.
        fut = out["future"].clone()
        actor = out["ids"][0, slot]
        margin = scorer.EGO_FRONT_M + o["agent_attr"][0, actor, 0]/2
        gap = margin + .5*(scorer.GAP_M+scorer.GAP_S*plan[:, 3])
        axis = torch.stack((plan[:, 2].cos(), plan[:, 2].sin()), -1)
        fut[0, :, slot, :, :, :2] = plan[:, :2]+gap[:, None]*axis
        b, no_col = rescore(driver.net, o, enc, out, fut)
        speed = paths[:, :8, 3].mean(-1)
        lateral = ((paths[a, 7, :2]-plan[7, :2])*torch.stack((-axis[7, 1], axis[7, 0]))).sum().abs()
        cases.append(dict(t=scene["t"], has_lead=has_lead, original=k, obstacle=a, headway=b, v=float(speed[k]),
                          obstacle_v=float(speed[a]), lateral=float(lateral), headway_v=float(speed[b]),
                          p=float(out["heads"][0, k, 0]), headway_p=float(no_col[k])))
    return cases


@torch.inference_mode()
def passing(driver):
    rows = []
    for name in ("s42-sd-dijon", "s57-munchen"):
        path = V2/DEV_RUN/(name+"-blocked")/"policy_scenes.jsonl.gz"
        for scene, obs, keys in observations(path):
            if scene["t"] > 3:
                break
            out = driver.diagnostics(obs)
            o = tensors(obs)
            enc = driver.net.encoder(o)
            fut = out["future"].clone()
            for i, slot in enumerate(out["ids"][0].tolist()):
                if slot < len(keys) and keys[slot] in ("900002", "900003", "900004"):
                    fut[0, :, i, :, :, :2] += 500.
            a, _ = rescore(driver.net, o, enc, out, fut)
            b = int(out["choice"].item())
            _, d = project(o["corridor"], out["paths"][:, :, :, :2])
            rows.append(dict(strip=name, t=scene["t"], open_d=float(d[0, a, -1]),
                             blocked_d=float(d[0, b, -1]), open_v=float(out["paths"][0, a, -1, 3]),
                             blocked_v=float(out["paths"][0, b, -1, 3])))
    return rows


@torch.inference_mode()
def inject(driver):
    """Keep the open observation and its proposals fixed. Add one parallel world track."""
    pairs = []
    for name in ("s42-sd-dijon", "s57-munchen"):
        for source, folder, suffix in (("raw", RUN_ROOT/"traffic-raw", "__raw"), ("teacher", V2/DEV_RUN, "")):
            path = folder/(name+"-open"+suffix)/"policy_scenes.jsonl.gz"
            for scene, obs, keys in observations(path):
                if scene["t"] > 15:
                    break
                out = driver.diagnostics(obs)
                k = int(out["choice"].item())
                o = tensors(obs)
                ref = o["corridor"]
                short = out["paths"][0, :, 4::5]
                s, d = project(ref, short[None, ..., :2])
                if d[0, k, -1] <= 2.5:
                    continue
                free = (~out["active"][0]).nonzero().flatten()
                if not len(free) or "900001" not in keys:
                    continue
                slot = 1 if not out["active"][0, 1] else int(free[0])
                at = take(ref, station(ref, s[:, k]).round().long())[0]
                left = at[:, 8]
                if not (left > 0).all():
                    continue
                enc = driver.net.encoder(o)
                attr = o["agent_attr"].clone()
                attr[0, out["ids"][0, slot]] = attr[0, keys.index("900001")]
                active = out["active"].clone()
                active[0, slot] = True
                future = out["future"].clone()
                normal = torch.stack((-at[:, 3], at[:, 2]), -1)
                # One identical blocker for all candidates and modes, alongside the open choice.
                future[0, :, slot, :, :, :2] = at[:, :2]+left[:, None]*normal
                future[0, :, slot, :, :, 2:4] = at[:, 2:4]*short[k, :, 3:4]
                b, _ = rescore(driver.net, dict(o, agent_attr=attr), enc, out, future, active)
                speed = short[:, :8, 3].mean(-1)
                pairs.append(dict(strip=name, source=source, t=scene["t"], original=k, blocked=b,
                                  open_d=float(d[0, k, -1]), blocked_d=float(d[0, b, -1]),
                                  open_v=float(speed[k]), blocked_v=float(speed[b])))
    return pairs


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("task", choices=("live", "intervene"))
    args = parser.parse_args()
    run = RUN_ROOT/args.run
    torch.set_num_threads(1)
    driver = V3Driver(run/"best.pt")
    driver.capture()
    if args.task == "live":
        data = live(driver)
        (run/"live.json").write_text(json.dumps(data))
        print(data["flagged"], data["safe"], data["counts"])
    else:
        cases = intervene(driver)
        pairs = passing(driver)
        injected = inject(driver)
        leads = [c for c in cases if c["has_lead"]]
        summary = dict(n=len(cases), lead_count=len(leads), obstacle_response=sum(
            c["obstacle"] != c["original"] and (c["obstacle_v"] < c["v"] or c["lateral"] > 2.)
            for c in cases), lower_score=sum(c["headway_p"] < c["p"] for c in leads),
            lower_speed=sum(c["headway_v"] < c["v"] for c in leads),
            injected=len(injected), inject_response=sum(
                c["blocked_d"] < 1. or c["blocked_v"] < c["open_v"] for c in injected),
            paired=len(pairs), open_left=sum(c["open_d"] > 2.5 for c in pairs),
            pass_to_follow=sum(c["open_d"] > 2.5 and abs(c["blocked_d"]) < 1 for c in pairs))
        print(summary)
        (run/"interventions.json").write_text(json.dumps(dict(summary=summary, cases=cases, clear_pairs=pairs, inject_pairs=injected),
                                                        indent=1, allow_nan=False))

