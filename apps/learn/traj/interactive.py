"""Offline route candidates and follower reactions for C7 recordings."""
import numpy as np

from . import scene as S, scorer as SC


def candidates(scene, times, lo, hi):
    path = np.asarray(scene["route"])
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    s -= S.route_project(np.zeros((1, 2)), path)[0][0]
    v = max(0., scene["ego"]["v"])
    limit = scene["ego"].get("speed_limit", -1)
    if limit <= 0:
        limit = v + hi * times[-1]
    acc = np.r_[np.linspace(lo, hi, 9), 0.]
    stop = scene.get("stop") or {}
    gap = stop.get("distance_m", -1)
    if stop.get("reason") and gap > 0:
        acc = np.r_[acc, max(lo, -v*v/(2*gap))]
    speed = np.clip(v + acc[:, None] * times, 0., np.maximum(limit, v + lo * times))
    ds = (speed + np.column_stack((np.full(len(acc), v), speed[:, :-1]))) * .5 * times[0]
    arc = ds.cumsum(1)
    steps = np.count_nonzero(arc.max(0) <= s[-1])
    if not steps:
        return None
    arc, speed = arc[:, :steps], speed[:, :steps]
    return on_route(path, s, arc, speed)


def on_route(path, s, arc, speed):
    steps = arc.shape[1]
    xy = np.stack([np.interp(arc, s, col) for col in path.T], -1)
    origin = np.array([np.interp(0., s, col) for col in path.T])
    xy -= origin * np.clip(1 - arc[..., None] / SC.EGO_FRONT_M, 0., 1.)
    diff = np.diff(xy, axis=1, prepend=np.zeros((len(xy), 1, 2)))
    yaw = np.arctan2(diff[..., 1], diff[..., 0])
    for j in range(1, steps):
        yaw[:, j] = np.where(speed[:, j-1] == 0, yaw[:, j-1], yaw[:, j])
    return np.concatenate((xy, yaw[..., None], speed[..., None]), -1)


def recorded_traffic(scene, grid, t):
    """From the present through t steps, including late arrivals and track ends."""
    tracks = scene["objects_future"]
    now = {str(int(o[8])): o[:4] for o in scene["objects"]}
    ids = list(tracks)
    n = len(ids)
    rows = np.zeros((n, t+1, 4))
    present = np.zeros((n, t+1), dtype=bool)
    sizes = np.array([scene["objects_future_info"][key][:2] for key in ids]).reshape(n, 2) / 2
    for i, key in enumerate(ids):
        if key in now:
            rows[i, 0] = now[key]
            present[i, 0] = True
        for dt, x, y, yaw, speed in tracks[key]:
            j = round(dt / grid.step)
            if 0 < j <= t:
                rows[i, j] = x, y, yaw, speed
                present[i, j] = True
    return rows, present, sizes


def traffic(scene, paths, grid, arrays):
    k, t = paths.shape[:2]
    rows, present, sizes = recorded_traffic(scene, grid, t)
    n = len(rows)
    centers = np.broadcast_to(rows[None, :, 1:, :2], (k, n, t, 2)).copy()
    world = dict(obj_c=centers, obj_yaw=rows[:, 1:, 2], obj_half=sizes,
                 lights=SC.lights_of(arrays), present=present[:, 1:])
    if not n:
        return world, 0.
    initial = np.zeros((k, 1, 4))
    initial[:, 0, 3] = arrays["ego_v"]
    ec, ey, eh = SC.ego_boxes(np.concatenate((initial, paths), 1), np.r_[0., grid.times[:t]], arrays)
    offset = np.zeros((k, n))
    speed = np.broadcast_to(rows[:, 0, 3], (k, n))
    mobile = (rows[:, :, 3].max(1) > 0) & present[:, 0]
    reactive = np.zeros_like(speed, dtype=bool)
    for j in range(t):
        x, y, heading, _ = rows[:, j].T
        ux, uy = np.cos(heading), np.sin(heading)
        cx = x + offset * ux
        cy = y + offset * uy
        dx = ec[:, j, :, None, 0] - cx[:, None]
        dy = ec[:, j, :, None, 1] - cy[:, None]
        forward = dx * ux + dy * uy
        side = dy * ux - dx * uy
        angle = ey[:, j, :, None] - heading
        same = (np.cos(angle) > 0) & (forward > 0) & (np.abs(side) < sizes[:, 1] + eh[:, 1, None])
        gap = np.where(same, forward - sizes[:, 0] - eh[:, 0, None], np.inf).min(1)
        lead = paths[:, j-1, 3:4] if j else arrays["ego_v"]
        dx = cx[:, :, None] - cx[:, None, :]
        dy = cy[:, :, None] - cy[:, None, :]
        ahead = dx*ux + dy*uy
        aligned = (np.cos(heading[:, None]-heading) > 0) & present[:, j, None]
        near = np.abs(dy*ux-dx*uy) < (sizes[:, 1, None]+sizes[:, 1])
        gaps = np.where(aligned & near & (ahead > 0), ahead-sizes[:, 0, None]-sizes[:, 0], np.inf)
        leader = gaps.argmin(1)
        nearest = gaps.min(1)
        reacts_to_ego = (gap < nearest)
        reactive |= reacts_to_ego | ((nearest < np.inf) & np.take_along_axis(reactive, leader, 1))
        reactive &= mobile & present[:, j] & present[:, j+1]
        lead = np.where(nearest < gap, np.take_along_axis(speed, leader, 1), lead)
        gap = np.minimum(gap, nearest)
        desired = 2 + np.maximum(0., speed*1.5 + speed*(speed-lead)/(2*np.sqrt(1.2*2)))
        idm = np.maximum(-9., 1.2*(1-(speed/30)**4-(desired/np.maximum(gap, .1))**2))
        after = np.maximum(0., speed + idm*grid.step)
        recorded = np.linalg.norm(rows[:, j+1, :2]-rows[:, j, :2], axis=1)
        offset = np.where(reactive, offset + grid.step*(speed+after)/2 - recorded, 0.)
        speed = np.where(reactive, after, rows[:, j+1, 3])
        yaw = rows[:, j+1, 2]
        centers[:, :, j, 0] += offset*np.cos(yaw)
        centers[:, :, j, 1] += offset*np.sin(yaw)
    return world, float(np.ptp(centers, axis=0).max())


def evaluate(scene, paths, grid):
    arrays = SC.scoring_inputs(scene, grid)
    world, response = traffic(scene, paths, grid, arrays)
    costs, details = SC.costs(paths, np.zeros(len(paths)), grid.times[:paths.shape[1]], arrays, world=world)
    feasible = np.isnan(details["collide_t"]) & (details["light_cross"] == 0) & (details["stop_cross"] == 0)
    utility = details["progress_m"] - sum(costs.values())
    return feasible, utility, response
