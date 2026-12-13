"""Road constraints for offline supervision of continuous truck plans."""
import numpy as np
import torch

from mppi import rig, road
from . import scene as S


def limits(scene, distance):
    """Posted/zone and set speed in m/s at drive-axle route distances."""
    ego = scene["ego"]
    current = ego.get("speed_limit", -1.)
    events = sorted((d - road.LIMIT_SDK_LEAD_M, v)
                    for d, v, *_ in scene.get("speed_limits", []) if v > 0)
    speeds = np.array([current if current > 0 else np.inf] + [v for _, v in events])
    index = np.searchsorted([d for d, _ in events], distance, side="right")
    return np.minimum(speeds[index], ego["set_speed"])


def route_limits(scene, obs, grid):
    route = np.asarray(scene["route"])
    origin = S.route_project([[0., 0.]], route)[0][0]
    arc = np.r_[0., np.linalg.norm(np.diff(route, axis=0), axis=1).cumsum()] - origin
    cap = limits(scene, arc)
    for i, (a, b) in enumerate(S._chunks(len(route), grid.pts)[:grid.route_chunks]):
        obs["map_attr"][i, 9:11] = cap[a:b].min() / S.SPEED, 1.


def project(pf, xy):
    """Project onto local tangents of the nearest metre stations without a dense raster."""
    p = torch.as_tensor(xy, dtype=torch.float32).reshape(-1, 2)
    line = torch.as_tensor(pf.xy, dtype=p.dtype)
    i = torch.cat([torch.cdist(chunk, line).argmin(1) for chunk in p.split(4096)]).numpy()
    i = i.reshape(xy.shape[:-1])
    dx, dy = np.moveaxis(np.asarray(xy) - pf.xy[i], -1, 0)
    c, s = np.cos(pf.heading[i]), np.sin(pf.heading[i])
    return pf.s[i] + c*dx + s*dy, c*dy - s*dx, c, s


def inspect_plans(decoder, scene, actions):
    """Return 10 Hz motions and per-candidate evidence before assigning imitation targets."""
    ego, cfg = scene["ego"], decoder.cfg
    v = ego["v"]
    pf = decoder.frame(scene)
    lanes = road.lane_points(scene)
    q = project(pf, np.concatenate([xy for xy, _ in lanes[1]])) if lanes[1] else None
    st = road.Stations.build(pf, scene, lanes_dense=lanes, q=q)
    u = decoder(scene, actions, pf)
    recovery = np.zeros_like(u[:1])
    decel = ego.get("limit_rule", {}).get("deceleration_mps2", road.PREVIEW_DECEL)
    recovery[..., 1] = -decel
    states, speed, *_ = decoder.states(scene, np.concatenate((u, recovery)))
    paths = decoder.paths(states[:-1], speed[:-1])
    s = project(pf, paths[..., :2])[0]
    cap = limits(scene, s)
    allowed = cap
    if v > limits(scene, 0.):
        allowed = np.maximum(cap, speed[-1].numpy())
    excess = np.maximum(paths[..., 3] - allowed, 0.)

    m = decoder.road.m
    tr = ego.get("trailer") or {}
    cover = decoder.road._cover(bool(tr.get("l2_m")), tr)
    centres, _, _ = rig.body_centres(states[:-1], cover["tractor"], cover["trailer"],
                                     cover.get("second"), m.hitch_offset_m, m.trailer_wheelbase_m,
                                     m.second_offset_m, m.second_wheelbase_m)
    station, offset, *_ = project(pf, centres)
    i = np.rint((station - pf.s[0])/road.STATION_M).astype(int).clip(0, len(pf.s)-1)
    width = cover["half_width"].numpy()
    outside = np.maximum(offset - st.edge_left[i], st.edge_right[i] - offset) + width
    return paths, dict(excess_m=excess.sum(1)*cfg.dt,
                       over_m=np.maximum(paths[..., 3] - cap, 0.).sum(1)*cfg.dt,
                       edge_m=outside.max((1, 2)).clip(min=0.),
                       beyond_m=(s.max(1) - pf.length_given).clip(min=0.),
                       covered=st.covered[i].mean((1, 2)))


def eligible(checks, stop, collide):
    return ((checks["excess_m"] == 0) & (checks["edge_m"] == 0) & (checks["beyond_m"] == 0)
            & (checks["covered"] > 0) & (stop == 0) & (collide == 0))
