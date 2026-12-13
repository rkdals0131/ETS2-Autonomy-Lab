"""The road MPPI (planner.RoadMppi) in closed loop through the synthetic toll checkpoint (scene.py) with
the near grid as its only view of the booths.

Every cycle builds a road scene in the ego frame of the truck: the route line (open: from the lane onto
the left booth's centre over ROUTE_SHIFT_S; blocked: straight on through the blocked middle booth), one
lane as wide as the booth along it, a low-speed zone row over the whole drive at the set speed (the stack's
zone spans hold its barriers, low_speed_zone.hpp), and the near field cut from the checkpoint's world-aligned
0.25 m grid (near.from_world). The plant is the planner's rollout model: the front angle rate planned for
the second step of the last answer (the steering delay of one step) and the acceleration request of the
first step of this one, in substeps. The check does not use the grid: the rig's rectangles against the
boxes (scene.clearance) and the drive axle's lateral offset inside the booth.
"""
from __future__ import annotations

import dataclasses
import math

import numpy as np
import torch

from traj import scorer as SC

from . import near as NR
from . import planner as P
from . import rig as R
from . import scene as S

SET_SPEED = 5.0
START_S = 480.0
ROUTE_SHIFT_S = (505.0, 545.0)
LANE_WIDTH_M = 4.0
TRAILER = {"c_m": 0.513, "l2_m": 7.937, "length_m": 13.6}


def route_lateral(sc: S.Scene, s, route: str):
    s = np.asarray(s, dtype=float)
    if route == "blocked":
        return np.zeros_like(s)
    q = np.clip((s - ROUTE_SHIFT_S[0]) / (ROUTE_SHIFT_S[1] - ROUTE_SHIFT_S[0]), 0, 1)
    return sc.target_lateral * q * q * (3 - 2 * q)


def body(m: R.RigModel) -> R.RigModel:
    """The rig's rectangles for the check: each side the larger of the planner's body (traj/scorer.py)
    and the rig model's."""
    return dataclasses.replace(m, front_m=max(m.front_m, SC.EGO_FRONT_M), rear_m=max(m.rear_m, SC.EGO_REAR_M),
                               half_width_m=max(m.half_width_m, SC.EGO_WIDTH_M / 2),
                               trailer_front_m=max(m.trailer_front_m, SC.TRAILER_FRONT_M),
                               trailer_rear_m=max(m.trailer_rear_m, TRAILER["length_m"] - SC.TRAILER_FRONT_M),
                               trailer_half_width_m=max(m.trailer_half_width_m, SC.TRAILER_WIDTH_M / 2))


def road_scene(sc: S.Scene, route: str, t, pose, v, a, front, hitch, trailer: bool):
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    s_now = float(sc.lane.frame(np.array([px, py]))[0])
    def local(ss):
        xy = sc.lane.world(ss, route_lateral(sc, ss, route))
        dx, dy = xy[:, 0] - px, xy[:, 1] - py
        return np.round(np.stack((dx * c + dy * s, -dx * s + dy * c), 1), 2).tolist()
    return {"t": round(t, 2), "pose": [px, py, yaw], "route": local(np.arange(s_now - 20, s_now + 121, 2.0)),
            "lanes": [{"pts": local(np.arange(s_now - 60, s_now + 151, 2.0)), "width_m": LANE_WIDTH_M, "kind": "road", "rel": 0, "on_route": True}],
            "objects": [], "lights": [], "junctions": [], "stop": {"reason": 0, "distance_m": -1.0}, "teacher": {"want_side": 0},
            "speed_limits": [[-1000.0, SET_SPEED, 1]],
            "ego": {"v": round(v, 2), "a": round(a, 2), "steer": round(front, 4), "hitch": round(hitch, 4), "set_speed": SET_SPEED,
                    "speed_limit": -1.0, "trailer": TRAILER if trailer else {}},
            "near": NR.from_world(sc.occupancy, sc.grid_x0, sc.grid_y0, sc.cell, pose)}


def advance(mp, plant_cfg, lag, state, v, a, front, pending, trailer, states):
    """Apply one answer, keeping the one-period steering delay and recording every physical substep."""
    commands = mp.mem.means[mp.mem.branch][2]
    # The warm-start mean can still ask for throttle when a short plan is held at rest.
    u = torch.tensor([[[pending, float(mp.mem.request[1][0])]]], dtype=torch.float64)
    for _ in range(round(mp.cfg.dt / plant_cfg.dt)):
        init = torch.tensor([front, v, a], dtype=torch.float64)
        st, sp, ac, de = P.rollout(plant_cfg, mp.m, state, init, u, trailer, lag)
        state, v, a, front = st[0, 0], float(sp[0, 0]), float(ac[0, 0]), float(de[0, 0])
        states.append(state.numpy().copy())
    return state, v, a, front, float(commands[1, 0])


def drive(route="open", trailer=True, device="cuda", samples=2048, seed=0, max_time_s=40.0, substeps=5):
    """Pass (done, no contact, clearance >= 0.52 m, inside the booth's tolerance), the smallest clearance
    and its box, the worst lateral error of the drive axle in the booth, the detour offsets seen, ms."""
    sc = S.toll_checkpoint()
    cfg = P.Config(samples=samples)
    mp = P.RoadMppi(cfg, device=device, seed=seed)
    plant_cfg = dataclasses.replace(cfg, dt=cfg.dt / substeps, steer_delay_s=0.0)
    lag_m = P.lag_matrix(plant_cfg, 1).double()
    xy0 = sc.lane.world(START_S, route_lateral(sc, START_S, route))
    state = torch.tensor([float(xy0[0]), float(xy0[1]), sc.lane.heading, 0.0], dtype=torch.float64)
    v, a, front, pending = SET_SPEED, 0.0, 0.0, 0.0
    states, ms, detours, branches = [state.numpy().copy()], [], set(), set()
    done = False
    for k in range(int(max_time_s / cfg.dt)):
        x, y, yaw, hitch = (float(q) for q in state)
        ans = mp.solve(road_scene(sc, route, k * cfg.dt, (x, y, yaw), v, a, front, hitch, trailer))
        ms.append(mp.last["ms"]["total"])
        detours.update((n, o) for n, o in mp.last.get("detour", {}).items())
        branches.add(mp.last["branch"])
        if not ans["traj"]:
            break
        state, v, a, front, pending = advance(mp, plant_cfg, lag_m, state, v, a, front, pending, trailer, states)
        kp = R.kingpin_pose(state, mp.m).numpy()
        rear = kp[:2] - (TRAILER["length_m"] - SC.TRAILER_FRONT_M) * np.array([math.cos(kp[2]), math.sin(kp[2])]) if trailer else \
            state.numpy()[:2] - SC.EGO_REAR_M * np.array([math.cos(float(state[2])), math.sin(float(state[2]))])
        if sc.lane.frame(rear)[0] > sc.end_s:
            done = True
            break
    arr = np.array(states)
    clear, closest = S.clearance(arr, body(mp.m), sc, trailer)
    lf = sc.lane.frame(arr[:, :2])
    inside = (lf[:, 0] >= sc.booth_s[0]) & (lf[:, 0] <= sc.booth_s[1])
    worst = float(np.abs(lf[inside, 1] - sc.target_lateral).max()) if inside.any() else math.inf
    booth_ok = bool(inside.any()) and worst <= sc.booth_tolerance
    return {"route": route, "trailer": trailer, "samples": samples, "seed": seed, "done": done, "time_s": round((k + 1) * cfg.dt, 1),
            "min_clearance_m": round(clear, 3), "closest": closest, "booth_worst_lateral_m": round(worst, 3),
            "booth_tolerance_m": round(sc.booth_tolerance, 3), "detour": sorted({round(o, 2) for _, o in detours}),
            "branches": sorted(branches), "max_hitch_deg": round(math.degrees(float(np.abs(arr[:, 3]).max())), 1),
            "solve_ms_p50": round(float(np.percentile(ms[1:] or ms, 50)), 1),
            "pass": done and booth_ok and clear >= 0.52}
