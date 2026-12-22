"""Step 0 offline lattice teacher. All candidates, including violations, retain their scores."""
from types import SimpleNamespace

import numpy as np
import torch

from mppi import planner as P, road
from . import road_teacher, scorer
from .scene import Grid, tracking_answer

GRID = Grid(route_chunks=16, obj_route=True, past=2.)


class CoupledDecoder:
    """교사와 수집기가 같은 RoadMppi 차량으로 후보 제어열을 전개한다."""
    def __init__(self):
        self.cfg = P.Config()
        self.road = P.RoadMppi(self.cfg, graph=False)
        self.t = np.arange(self.cfg.horizon) * self.cfg.dt

    def states(self, scene, u):
        ego = scene["ego"]
        trailer = ego.get("trailer") or {}
        start = [0., 0., 0., float(ego.get("hitch", 0.))]
        if trailer.get("second"):
            start.append(float(trailer["second"]["hitch"]))
        init = [float(ego.get(k, 0.)) for k in ("steer", "v", "a")]
        return P.rollout(self.cfg, self.road.m, torch.tensor(start), torch.tensor(init),
                         torch.as_tensor(u, dtype=torch.float32), bool(trailer))

    @staticmethod
    def paths(poses, speeds):
        return torch.cat((poses[..., :3], speeds[..., None]), -1).numpy()


def total_score(safety, quality, value=0., value_weight=0.):
    """Shared by teacher and RAW heads. Last axis is in spec 3.1 order."""
    q = (3 * quality[..., 0] + 2.5 * quality[..., 1] + 1.5 * quality[..., 2]
         + .5 * quality[..., 3] + value_weight * value) / (7.5 + value_weight)
    return safety.prod(-1) * (.1 + .9 * q)


def stop_speed(distance, cfg):
    """Invert lag * v + v² / (2 * deceleration) <= available bumper travel."""
    dv = cfg.stop_decel * cfg.accel_lag_s
    room = np.maximum(distance - cfg.stop_margin_m, 0.)
    return np.sqrt(dv**2 + 2 * cfg.stop_decel * room) - dv


def speed_profile(scene, pf, stations, line, cfg):
    """Strict posted limits, including zone exits, and approach speeds at metre stations."""
    s = pf.s
    ego = scene["ego"]
    cap = np.minimum(road_teacher.limits(scene, s), stations.v_ref)
    for d, k in scene.get("curves", []):
        if 0 <= d <= s[-1] and k > 0:
            i = int(round((d - s[0]) / road.STATION_M))
            cap[i] = min(cap[i], np.sqrt(road.LAT_ACCEL_MAX / k))
    cap = road._cap_ahead(cap, s, np.inf, road.curve_rule(ego)[1])
    cap = road.junction_ahead(road.curves_past(cap, s, scene), s, scene)
    return np.minimum(cap, stop_speed(line - s, cfg))


def observe(decoder, scene):
    # Use the v3 lateral limit even on rigs whose game style permits faster curves.
    ego = scene["ego"]
    decoder.road._set_rig(ego)
    geometry = dict(scene, ego=dict(ego, speed_limit=-1., style=dict(
        ego.get("style", {}), curve_lateral_mps2=road.LAT_ACCEL_MAX)))
    native = decoder.road.native
    if native:
        xy, heading, s, length = native.path(scene["route"], 260.)
        pf = SimpleNamespace(xy=xy, heading=heading, s=s, length_given=length)
        points, traffic = native.prepare(geometry, GRID.times)
        q = np.asarray(road_teacher.project(pf, points), dtype=np.float32)
        st = native.stations(pf, geometry, q)
    else:
        pf = road.PathFrame.build(scene["route"], 260.)
        st = road.Stations.build(pf, geometry)
        traffic = road.predict_objects(scene, GRID.times)
    end = min(pf.length_given, pf.s[st.covered].max(initial=0.))
    stop = scene.get("stop", {})
    reason, dist = stop.get("reason", 0), stop.get("distance_m", -1.)
    # The stop-sign state machine releases a served sign. Countdown values are unavailable at deployment.
    lights = [(d, state, np.nan, False) for d, state, *_ in scene.get("lights", []) if d >= 0]
    line = min((d for d, state, *_ in lights if state in (scorer.RED, scorer.RED_AMBER)
                or (state == scorer.AMBER_TO_RED and scorer.amber_stoppable(d, ego["v"]))), default=np.inf)
    if reason in (1, 2, 3, 4, 5, 6) and dist >= 0:
        line = min(line, dist)
    goal = (scene.get("goal") or {}).get("d_m", np.inf)
    line = min(line, goal)
    cap = speed_profile(dict(scene, ego=dict(ego, style=geometry["ego"]["style"])), pf, st, line, decoder.cfg)
    return SimpleNamespace(pf=pf, st=st, exit_need=scene.get("exit_need"), cap=cap, end=end, traffic=traffic, lights=lights,
                           stop_decel=decoder.cfg.stop_decel,
                           goal=goal, line=line)


def lattice(decoder, scene, world, mppi, rng):
    """Cross longitudinal profiles with centre, lateral clearances and available neighbour lanes."""
    cfg, ego = decoder.cfg, scene["ego"]
    pf, st = world.pf, world.st
    v, a = ego["v"], ego["a"]
    targets = [np.full_like(pf.s, d) for d in (0., -.25, .25, -.5, .5, -.85, .85)]
    within_lane = len(targets)
    for lane in (st.left, st.right):
        adjacent = np.isfinite(lane) & (pf.s >= 0) & (pf.s <= world.end)
        if adjacent.any():
            targets.append(np.where(adjacent, lane, 0.))
    targets = np.stack(targets)
    # Replanning partway through a lane change must preserve its lateral progress.
    if len(targets) > within_lane:
        _, off0, *_ = road_teacher.project(pf, np.zeros((1, 2)))
        d0 = float(off0[0])
        origin = np.searchsorted(pf.s, 0.)
        for target in targets[within_lane:]:
            rem = max(abs(float(target[origin])-d0), 1.)
            ramp = max(3.5*v*min(rem/4.5, 1.), 15.)
            u = np.clip(pf.s/ramp, 0., 1.)
            target[:] = d0 + (target-d0)*(u**2 * (3-2*u))
    args = cfg, decoder.road.m, pf, v, a, ego["steer"]
    limit = min(world.line, world.end - scorer.EGO_FRONT_M)
    line = limit + scorer.EGO_FRONT_M - cfg.stop_margin_m
    nominal = P.tracker_seed(*args, targets, np.full(len(targets), line), world.cap, decoder.road.native)
    t = decoder.t
    brake = -v*v / (2 * max(limit - cfg.stop_margin_m - cfg.accel_lag_s*v, .1))
    levels = np.array([cfg.accel_min, -2., -1., -.5, 0., .4, .8, cfg.accel_max,
                       brake, a]).clip(cfg.accel_min, cfg.accel_max)
    profiles = levels[:, None] * np.ones_like(t)
    profiles = np.vstack((profiles, np.interp(t, [0, 2, 4, 6], [.8, .8, -1., 0.]),
                          np.interp(t, [0, 2, 4, 6], [-1., -1., .8, 0.])))
    requests = np.tile(profiles, (len(targets), 1))
    grid = P.tracker_seed(*args, np.repeat(targets, len(profiles), axis=0), None, None, requests=requests)
    # Perturb the full horizon of the cap-following seed, independently of the MPPI answer.
    random = nominal[rng.integers(len(nominal), size=8)].copy()
    for plan in random:
        plan[:, 1] += np.interp(t, np.arange(8), rng.normal(0., .4, 8))
    random[..., 1] = random[..., 1].clip(cfg.accel_min, cfg.accel_max)
    ctrl = mppi["controls"]
    delta = np.asarray(ctrl["steer"][:cfg.horizon]) * P.WHEEL_PER_APPLIED
    expert = np.column_stack((np.diff(delta, prepend=ego["steer"]) / cfg.dt, ctrl["accel"]))
    pool = [expert[None], nominal, grid, random]
    centers, heading, half, _, speed = world.traffic
    if len(centers):
        station, d, c, s = road_teacher.project(pf, centers[:, 0])
        along = c*np.cos(heading[:, 0]) + s*np.sin(heading[:, 0])
        rear = station - half[:, 0] - speed*along*GRID.times[0]
        lead = ((along > 0) & (rear > scorer.EGO_FRONT_M)
                & (abs(d) < scorer.EGO_WIDTH_M/2 + half[:, 1]))
        if lead.any():
            j = np.where(lead, rear, np.inf).argmin()
            # IDM with the same acceleration lag and standstill clearance as the plant.
            gap, u, acc, distance = rear[j]-scorer.EGO_FRONT_M, v, a, 0.
            req = np.empty_like(t)
            for k in range(len(t)):
                closing = u-speed[j]
                desired = cfg.lead_gap_m + max(0., u*(scorer.GAP_S + closing /
                    (2*np.sqrt(P.IDM_ACCEL*cfg.stop_decel))))
                cap = max(.5, np.interp(distance, pf.s, world.cap))
                follow = P.IDM_ACCEL*(1-(u/cap)**4-(desired/max(gap, .1))**2)
                req[k] = max(cfg.accel_min, min(nominal[0, k, 1], follow))
                acc += (req[k]-acc)*cfg.dt/cfg.accel_lag_s
                u = max(0., u + acc*cfg.dt)
                distance += u*cfg.dt
                gap += (speed[j]-u)*cfg.dt
            pool.append(P.tracker_seed(*args, targets[:1], None, None, requests=req[None]))
            if speed[j] < cfg.lead_stopped_mps:
                stop = min(line, rear[j]-cfg.lead_gap_m)
                pool.append(P.tracker_seed(*args, targets[:1], np.array([stop]), world.cap, decoder.road.native))
    return np.concatenate(pool)


def body_scores(scene, world, paths):
    """Project oriented body corners, including the initial footprint for edge recovery."""
    pf, st = world.pf, world.st
    arrays = scorer.scoring_inputs(scene, GRID)
    now = np.zeros_like(paths[:, :1])
    # Score the boundary at every 0.1 s control step. The traffic model uses 0.5 s.
    stride = paths.shape[1] // len(GRID.times)
    times = np.arange(paths.shape[1]+1) * (GRID.times[0]/stride)
    centers, yaw, half = scorer.ego_boxes(np.concatenate((now, paths), 1), times, arrays)
    c, s = np.cos(yaw), np.sin(yaw)
    forward = np.stack((c, s), -1) * half[:, :1]
    side = np.stack((-s, c), -1) * half[:, 1:]
    corners = np.stack([centers + f*forward + l*side for f in (-1, 1) for l in (-1, 1)], -2)
    station, offset, *_ = road_teacher.project(pf, corners)
    i = np.rint((station - pf.s[0])/road.STATION_M).astype(int).clip(0, len(pf.s)-1)
    outside = np.maximum(offset - st.edge_left[i], st.edge_right[i] - offset).max((2, 3)).clip(min=0.)
    peak = outside[:, 1:].max(1)
    recovering = (outside[:, -1] < outside[:, 0]) & (peak <= outside[:, 0])
    edge = np.where(recovering, outside[:, -1], peak)
    drivable = np.where(edge > .05, np.exp(-3 * edge), 1.)
    paths = paths[:, stride-1::stride]
    front = station[:, stride::stride].max((2, 3))
    valid_obs_mask = front <= world.end
    room = world.end - front
    can_stop = paths[..., 3]**2 <= 2 * world.stop_decel * room
    drivable *= (valid_obs_mask & can_stop).all(1)

    oc, oy, oh, *_ = world.traffic
    no_col = np.ones(len(paths))
    if len(oc):
        # Every hypothesis is a possible occupancy, not a measured counterfactual.
        oc, oy = oc.transpose(1, 0, 2), oy.T
        hit = scorer._boxes_overlap(centers[:, stride::stride, :, None], half[:, None], yaw[:, stride::stride, :, None],
                                    oc[:, None], oh, oy[:, None]).any((1, 2, 3))
        h = paths[..., 2, None]
        dx, dy = np.moveaxis(oc - paths[:, :, None, :2], -1, 0)
        x = np.cos(h)*dx + np.sin(h)*dy
        y = np.cos(h)*dy - np.sin(h)*dx
        c, s = np.abs(np.cos(oy-h)), np.abs(np.sin(oy-h))
        gap = x - c*oh[:, 0] - s*oh[:, 1] - scorer.EGO_FRONT_M
        ahead = (x > 0) & (np.abs(y) < scorer.EGO_WIDTH_M/2 + s*oh[:, 0] + c*oh[:, 1])
        need = scorer.GAP_M + scorer.GAP_S * paths[..., 3, None]
        ratio = np.where(ahead, gap/need, 1.).min((1, 2)).clip(0, 1)
        no_col = np.where(hit, 0., .2 + .8*ratio)
    return no_col, drivable, valid_obs_mask, edge


def multi_exit(delta, deadline):
    return (abs(delta) >= 2) & (deadline >= 0) & (deadline <= 260)


def exit_credit(where, toward, inside, progress, deadline):
    return where(toward, 1., where(inside, .5, 0.)) * (progress <= deadline)


def exit_targets(world):
    """Signed lane ranks increase to the right. A missing requirement keeps legacy scoring."""
    need = getattr(world, "exit_need", None)
    st = world.st
    if not need or not multi_exit(need["delta"], need["distance_m"]):
        return st.left_on, st.right_on, False
    right = need["delta"] > 0
    return np.isfinite(st.left) & (not right), np.isfinite(st.right) & right, True


def route_progress(world, progress, offset):
    """Discount parallel lanes only while the current lane remains on route."""
    st, pf = world.st, world.pf
    i = np.rint((progress - pf.s[0])/road.STATION_M).astype(int).clip(0, len(pf.s)-1)
    l, r, multi = exit_targets(world)
    left = l[i] & np.isfinite(st.left[i])
    right = r[i] & np.isfinite(st.right[i])
    branch = np.minimum(np.where(left, np.abs(offset - st.left[i]), np.inf),
                        np.where(right, np.abs(offset - st.right[i]), np.inf))
    half = st.width[i]/2
    in_own = st.own_on[i] & (np.abs(offset) <= half)
    in_branch = branch <= half
    no_route = ~st.own_on[i] & ~(left | right)
    credit = np.where(in_own | no_route, 1., np.where(in_branch, np.where(st.own_on[i], .60, 1.), 0.))
    if multi:
        # One move toward the exit, staying, one move away. No credit past the missed turn.
        credit = exit_credit(np.where, in_branch, np.abs(offset) <= half, progress, world.exit_need["distance_m"])
    ds = np.diff(progress, axis=1, prepend=0.)
    return (credit * ds).sum(1)


def evaluate(decoder, scene, world, controls, previous=None, induced=None, emergency=False):
    """Evaluate [candidate, 80, 2] controls. Induced braking and ACC events need execution evidence."""
    poses, speed, _, angle = decoder.states(scene, controls)
    paths = decoder.paths(poses, speed)
    ego, dt = scene["ego"], decoder.cfg.dt
    no_col, drivable, valid, edge = body_scores(scene, world, paths)
    progress, offset, *_ = road_teacher.project(world.pf, paths[..., :2])
    v = paths[..., 3]
    cap = np.interp(progress, world.pf.s, world.cap)
    allowed = cap
    if ego["v"] > np.interp(0., world.pf.s, world.cap):
        ref, _ = road.decel_floor(world.cap, world.pf.s, 0., ego["v"], scene, decoder.cfg.stop_decel)
        allowed = np.interp(progress, world.pf.s, ref)
    excess = np.maximum(v - allowed, 0.).sum(1) * dt
    times = decoder.t + dt
    broke, _ = scorer.light_breaks(progress, v, times, ego["v"], world.lights)
    reach = progress.max(1)
    stop = scene.get("stop", {})
    if stop.get("reason") in (1, 2, 4, 5, 6) and stop["distance_m"] >= 0:
        broke |= scorer.signal_reached(reach, stop["distance_m"])
    if stop.get("reason") == 3 and stop["distance_m"] >= 0:
        broke |= reach > stop["distance_m"] + 1.
    broke |= reach > world.goal + 1.
    broke |= v[:, -1] > stop_speed(world.line - progress[:, -1], decoder.cfg)
    safety = np.stack((no_col, drivable, ~broke, np.exp(-.2 * excess)), -1)
    prog = (route_progress(world, progress, offset) / np.maximum(cap.sum(1)*dt, 10.)).clip(0, 1)
    lon = np.diff(v, axis=1, prepend=ego["v"]) / dt
    lat = v * np.diff(np.unwrap(paths[..., 2], axis=1), axis=1, prepend=0.) / dt
    jerk = np.diff(lon, axis=1, prepend=ego["a"]) / dt
    rate = np.diff(angle.numpy(), axis=1, prepend=ego["steer"]) / dt
    cost = (.15*lon**2 + .60*np.maximum(np.abs(lat)-1.2, 0.)**2 + .45*jerk**2 + .80*rate**2).mean(1)
    comfort = (np.exp(-cost) - .2 * emergency).clip(0., 1.)
    courtesy = np.ones(len(paths)) if induced is None else np.clip((3.-induced)/2, 0., 1.)
    continuity = np.ones(len(paths))
    if previous is not None:
        stamp, xy = previous
        age = scene["t"] - stamp
        overlap = (times <= 2.) & (age + times <= times[-1])
        if 0 < age and overlap.any():
            last = road.to_ego(scene["pose"], xy)
            target = np.column_stack([np.interp(age + times[overlap], times, col) for col in last.T])
            error = np.linalg.norm(paths[:, overlap, :2] - target, axis=-1).mean(1)
            continuity = np.exp(-.5 * error)
    quality = np.stack((prog, comfort, courtesy, continuity), -1)
    return SimpleNamespace(paths=paths, edge=edge, angles=angle.numpy(), safety=safety, quality=quality,
                           valid_obs_mask=valid, score=total_score(safety, quality))


class Teacher:
    def __init__(self, expert, seed):
        self.expert = expert
        self.record = None
        self.decoder = CoupledDecoder()
        self.reset_episode(seed)

    def reset_episode(self, seed):
        self.expert.reset_episode(seed)
        self.rng = np.random.default_rng(seed)
        self.previous = None
        self.last = {}

    def warm(self):
        return self.expert.warm()

    @torch.inference_mode()
    def solve(self, scene, preview=None):
        world = observe(self.decoder, scene)
        expert = self.expert.solve(scene, preview)
        controls = lattice(self.decoder, scene, world, expert, self.rng)
        result = evaluate(self.decoder, scene, world, controls, self.previous)
        k = int(result.score.argmax())
        if result.score[k] == 0.:
            # No positive-score path. Break the tie by the shortest stopping distance.
            k = int(result.paths[..., 3].sum(1).argmin())
        path = result.paths[k]
        self.previous = scene["t"], road.to_world(scene["pose"], path[:, :2])
        self.last = dict(branch="v3-teacher", choice=k, count=len(controls), score=float(result.score[k]),
                         safety=result.safety[k].tolist(), quality=result.quality[k].tolist(),
                         mppi_score=float(result.score[0]))
        answer = tracking_answer(scene, path)
        steer = result.angles[k] / P.WHEEL_PER_APPLIED
        answer["controls"] = dict(dt=self.decoder.cfg.dt, steer=np.append(steer, steer[-1]).tolist(),
                                  accel=controls[k, :, 1].tolist())
        if self.record is not None:
            self.record(scene, world, controls, result, k, answer)
        return answer
