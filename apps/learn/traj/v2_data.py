"""Build plan-conditioned training examples from the city simulator's 10 Hz scene stream."""
import argparse
import gzip
import json
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import torch

from mppi import planner as P
from . import counterfactual, experience, road_teacher, scene as S, scorer
from .integrated import COSTS, Decoder

GRID = S.Grid(route_chunks=16, obj_route=True, past=2.)
INPUTS = tuple(k for k in S.INPUT_NAMES if k != "stop") + ("history", "bodies")


def plan_history(previous, scene):
    """Speed tracking error and previous acceleration over the same upcoming half second."""
    if previous is None:
        return np.zeros(3, np.float32)
    stamp, traj = previous
    age = scene["t"] - stamp
    dt = GRID.times[0]
    if not 0 < age < dt or stamp + traj[-1][0] < scene["t"] + dt:
        return np.zeros(3, np.float32)
    points = np.asarray(traj)
    now, ahead = np.interp([age, age + dt], points[:, 0], points[:, 4])
    return np.array([scene["ego"]["v"] - now, (ahead-now)/dt, age], np.float32)


def recorded_plans(folder, times=None):
    requested = None if times is None else set(times)
    plans = {}
    previous = None
    with gzip.open(folder/"policy_scenes.jsonl.gz") as stream:
        for line in stream:
            row = json.loads(line)
            scene = row["scene"]
            t = np.float32(scene["t"])
            if requested is None or t in requested:
                plans[t] = plan_history(previous, scene)
            previous = (scene["t"], row["answer"]["traj"])
    return plans if times is None else np.stack([plans[t] for t in times])


class CoupledDecoder(Decoder):
    def lateral(self, pf, actions, request, v, a):
        """Place lateral knots at the distances reached under each held acceleration profile."""
        u = torch.zeros(len(actions), self.cfg.horizon, 2)
        u[:, :, 1] = torch.as_tensor(request[:, ::P.TRACKER_STEPS]).repeat_interleave(P.TRACKER_STEPS, 1)
        init = torch.tensor([0., v, a])
        speed = P.rollout(self.cfg, self.road.m, torch.zeros(4), init, u, False)[1]
        step = round(1 / self.cfg.dt)
        distances = (speed.cumsum(1) * self.cfg.dt)[:, step-1::step].numpy()
        targets = []
        for s, plan in zip(distances, actions):
            moving = np.diff(s, prepend=0.) > 0
            targets.append(np.interp(pf.s, s[moving], plan[moving, 0]) if moving.any() else np.zeros_like(pf.s))
        return np.stack(targets)


def observations(scene, past, road_limits=False):
    """Match 0.5-second past snapshots by actor ID in today's tractor frame."""
    x, y, yaw = scene["pose"]
    c, s = np.cos(yaw), np.sin(yaw)
    history = np.zeros((GRID.past_points, 7), np.float32)
    tracks = {}
    for frame in past:
        dt = frame["t"] - scene["t"]
        j = round(-dt / GRID.past_step)
        if not 1 <= j <= GRID.past_points or abs(dt + j*GRID.past_step) > .05:
            continue
        px, py, h = frame["pose"]
        dx, dy = c*(px-x)+s*(py-y), c*(py-y)-s*(px-x)
        theta = h-yaw
        e = frame["ego"]
        history[j-1] = [dx/S.POS, dy/S.POS, np.arctan2(np.sin(theta), np.cos(theta)),
                        e["v"]/S.SPEED, e["a"]/S.ACC, e["steer"], 1.]
        ch, sh = np.cos(theta), np.sin(theta)
        for ox, oy, ang, speed, _, _, _, _, key, *_ in frame["objects"]:
            tracks.setdefault(str(int(key)), []).append(
                [dt, dx+ch*ox-sh*oy, dy+sh*ox+ch*oy, theta+ang, speed])
    obs = scorer.scoring_inputs(dict(scene, objects_past=tracks), GRID)
    if road_limits:
        road_teacher.route_limits(scene, obs, GRID)
    obs["ego"][11:16] = 0.
    obs["light"][:, 1:3] = 0.
    obs["history"] = history
    centers, headings, half = scorer.ego_boxes(np.zeros((1, 1, 4)), np.zeros(1), obs)
    bodies = np.zeros((4, 8), np.float32)
    n = len(half)
    bodies[:n, :5] = np.column_stack((centers[0, 0]/10, headings[0, 0], half/10))
    bodies[:n, 7] = 1.
    tr = scene["ego"].get("trailer") or {}
    for row, link in ((1, tr), (n-1, tr.get("second"))):
        if link:
            bodies[row, 5:7] = [link["c_m"]/10, link["l2_m"]/10]
    obs["bodies"] = bodies
    return obs


def evaluate(sample, obs, paths, follower):
    recorded, world, lost, brake = counterfactual.traffic(sample, paths, GRID, obs, follower)
    terms, facts = scorer.costs(paths, np.zeros(len(paths)), GRID.times, obs, world=world)
    outcomes = np.column_stack((facts["progress_m"], *(terms[k] for k in COSTS), lost, brake))
    # The counterfactual teacher only moves a car along its recorded heading.
    yaw = recorded["obj_yaw"]
    tangent = np.stack((np.cos(yaw), np.sin(yaw)), -1)
    offset = ((world["obj_c"] - recorded["obj_c"]) * tangent).sum(-1)
    ids = {key: j for j, key in enumerate(sample["objects_future"])}
    actors = sorted(sample["objects"], key=lambda o: np.hypot(o[0], o[1]))
    valid = np.zeros((GRID.objects, GRID.steps), bool)
    shift = np.zeros((len(paths), GRID.objects, GRID.steps), np.float32)
    xy = np.zeros((GRID.objects, GRID.steps, 2), np.float32)
    for i, obj in enumerate(actors[:GRID.objects]):
        j = ids.get(str(int(obj[8])))
        if j is not None:
            valid[i] = recorded["present"][j]
            xy[i] = recorded["obj_c"][j]
            shift[:, i] = offset[:, j]
    return dict(outcome=outcomes, valid=valid, shift=shift, xy=xy)


def visits(path, stride, past):
    next_t = 0.
    previous = None
    with gzip.open(path, "rt", encoding="utf8") as stream:
        for line in stream:
            row = json.loads(line)
            frame = row["scene"]
            if frame["objects"]:
                raise ValueError("relabel only unoccupied drives")
            past.append(frame)
            if frame["t"] >= next_t - 1e-6 and len(frame["route"]) >= 2:
                yield S.finite_scene(frame), previous, []
                next_t = frame["t"] + stride
            previous = frame["t"], row["answer"]["traj"]


def collect(args, directory, expert=None, student=None):
    torch.set_num_threads(1)
    name = directory.name
    follower = counterfactual.load(args.follower) if args.follower else None
    decoder = CoupledDecoder()
    rng = np.random.default_rng(args.seed)
    rows = []
    past = deque(maxlen=21)
    frames = visits if expert else experience.windows
    if expert:
        expert.reset_episode(args.seed)
    for scene, answer, later in frames(directory/"policy_scenes.jsonl.gz", args.stride, past):
        if expert:
            student.last_plan = answer
            answer = expert.solve(scene)
            obs, state, inputs, proposals = student.propose(scene, past)
            proposals = proposals[0].numpy()
        else:
            obs = observations(scene, past, args.empty_road)
        action = experience.search(scene, answer, decoder.cfg, rng, args.candidates)
        if expert:
            action[-len(proposals):] = proposals
        sample = experience.future(scene, later)
        if args.empty_road:
            if sample["objects"] or sample["objects_future"]:
                raise ValueError("empty-road supervision requires --no-traffic without injected actors")
            full, checks = road_teacher.inspect_plans(decoder, scene, action)
        else:
            full = decoder.rollout(scene, decoder(scene, action))
        paths = full[:, 4::5]
        targets = evaluate(sample, obs, paths, follower)
        if args.empty_road:
            ok = road_teacher.eligible(checks, *targets["outcome"][:, 1:3].T)
            targets.update(checks, eligible=ok, t=scene["t"])
            if expert:
                student.rank(state, inputs, torch.from_numpy(proposals[None]), full[-len(proposals):])
                targets["visited_choice"] = len(action) - len(proposals) + student.last["choice"]
        rows.append(dict(**{k: obs[k] for k in INPUTS}, action=action, paths=paths, **targets))
    np.savez_compressed(args.out/(name+".npz"),
                        **{k: np.asarray([row[k] for row in rows], np.float32) for k in rows[0]})
    return name, len(rows)


def main():
    from functools import partial
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", type=Path, nargs="+")
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--follower", type=Path, help="original traffic pilot")
    mode.add_argument("--empty-road", action="store_true", help="constrained search on empty MPPI drives")
    ap.add_argument("--relabel", type=Path, help="checkpoint that visited these empty roads, replan with MPPI")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--stride", type=float, default=1.)
    ap.add_argument("--candidates", type=int, default=24)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=1)
    args = ap.parse_args()
    if len({p.name for p in args.runs}) != len(args.runs):
        ap.error("choose a single source for each episode")
    if args.relabel:
        from .v2 import Driver
        if not args.empty_road or args.jobs != 1:
            ap.error("relabel visits with --empty-road and one resident expert")
        torch.set_num_threads(1)
        student = Driver(args.relabel)
        if not student.road_limits or args.candidates < len(student.net.anchors)+2:
            ap.error("relabel needs a road checkpoint and space for the teacher and student proposals")
        expert = P.RoadMppi(device="cuda" if torch.cuda.is_available() else "cpu")
        args.out.mkdir(parents=True)
        for run in args.runs:
            print(*collect(args, run, expert, student), flush=True)
        return
    args.out.mkdir(parents=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        for name, count in pool.map(partial(collect, args), args.runs):
            print(name, count, flush=True)


if __name__ == "__main__":
    main()
