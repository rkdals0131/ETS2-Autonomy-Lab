"""The road MPPI's scene preparation in C++ (ros2/src/ets2_autonomy/src/planning/mppi_world.hpp through apps/sim's
mppi_world.dll, ctypes): lane chunks and lane points, the object hypotheses, the stations and the tracker seed,
computed as road.py and planner.tracker_seed compute them in numpy.

load() finds the DLL (MPPI_WORLD_DLL, else this tree's apps/sim/build/mppi_world.dll) once per process; without
it, one line on stderr and None (the planner then prepares in numpy).
"""
from __future__ import annotations

import ctypes
import math
import os
import pathlib
import sys

import numpy as np

from traj import scorer as SC

from . import road as W

ROOT = pathlib.Path(__file__).resolve().parents[3]
DEFAULT_DLL = ROOT / "apps" / "sim" / "build" / "mppi_world.dll"

_lib = None
_tried = False


def road_params() -> np.ndarray:
    """road.py's and traj/scorer.py's constants in mppi_world.hpp's Params order."""
    return np.array([W.STATION_M, SC.LANE_JOIN_M, SC.LANE_TURN_RAD, SC.LANE_MATCH_M, math.cos(SC.LANE_HEADING_RAD), SC.BRANCHES,
                     SC.SPEED_CAP_MPS, SC.OBJ_DEFAULT_M[0], SC.OBJ_DEFAULT_M[1], math.cos(W.SAME_HEADING_RAD), W.SAME_OFFSET_M,
                     W.ADJ_BAND[0], W.ADJ_BAND[1], W.FOLLOW_DEPTH, W.FOLLOW_MAX_M, W.JUNCTION_ROOM_M, W.LANE_WIDTH_DEFAULT_M,
                     W.LAT_ACCEL_MAX, W.PREVIEW_DECEL, 0.0], dtype=np.float64)


def load(path=None):
    """The DLL with its signatures set, or None (reported once on stderr) when it is not there."""
    global _lib, _tried
    if _tried and path is None:
        return _lib
    _tried = True
    p = pathlib.Path(path or os.environ.get("MPPI_WORLD_DLL") or DEFAULT_DLL)
    if not p.is_file():
        print(f"mppi: no {p}; the scene preparation runs in numpy", file=sys.stderr, flush=True)
        _lib = None
        return None
    lib = ctypes.CDLL(str(p.resolve()))
    c, ptr, i64 = ctypes, ctypes.c_void_p, ctypes.c_int64
    lib.mppi_world_param_count.restype = c.c_int
    lib.mppi_world_seed_param_count.restype = c.c_int
    lib.mppi_world_default_params.argtypes = [ptr]
    lib.mppi_world_create.restype = ptr
    lib.mppi_world_destroy.argtypes = [ptr]
    lib.mppi_world_error.restype = c.c_char_p
    lib.mppi_world_error.argtypes = [ptr]
    lib.mppi_world_prepare.argtypes = [ptr, ptr, ptr, ptr, c.c_int, ptr, ptr, c.c_int, ptr, c.c_int, ptr]
    lib.mppi_world_lane_points.argtypes = [ptr, ptr]
    lib.mppi_world_objects.argtypes = [ptr, ptr, ptr, ptr, ptr, ptr]
    if not hasattr(lib, "mppi_world_matches"):
        raise RuntimeError(f"{p} does not match native.py (no mppi_world_matches: rebuild the apps/sim target mppi_world)")
    lib.mppi_world_matches.argtypes = [ptr, ptr, ptr]
    lib.mppi_world_stations.argtypes = [ptr, ptr, ptr, c.c_int, ptr, i64, c.c_double, c.c_double, ptr, ptr]
    lib.mppi_world_path.argtypes = [ptr, ptr, c.c_int, c.c_double, c.c_double, c.c_double, i64, ptr, ptr, ptr, ptr, ptr]
    lib.mppi_world_tracker_seed.argtypes =[ptr, ptr, ptr, ptr, ptr, c.c_int, ptr, ptr, c.c_int, ptr, c.c_double, c.c_double,
                                            c.c_double, ptr]
    if lib.mppi_world_param_count() != len(road_params()):
        raise RuntimeError(f"{p} does not match native.py (parameter count)")
    _lib = lib
    return lib


def _f64(a, shape_tail=None):
    a = np.ascontiguousarray(a, dtype=np.float64)
    return a if shape_tail is None else a.reshape((-1,) + shape_tail)


class Native:
    """One DLL handle (per planner)."""

    def __init__(self, lib):
        self.lib = lib
        self.h = lib.mppi_world_create()
        self.params = road_params()

    def __del__(self):
        if getattr(self, "h", None):
            self.lib.mppi_world_destroy(self.h)
            self.h = None

    def _ok(self, rc):
        if rc:
            raise RuntimeError("mppi_world: " + self.lib.mppi_world_error(self.h).decode("utf-8", "replace"))

    def path(self, route, ahead_m):
        """PathFrame.build's stations: (xy [N, 2], heading [N], s [N], length_given)."""
        r = _f64(route if len(route) else np.zeros((0, 2)), (2,))
        cap = int(math.ceil(ahead_m + W.BEHIND_M)) + 2
        xy, hd, s = np.empty((cap, 2)), np.empty(cap), np.empty(cap)
        n, length = np.zeros(1, dtype=np.int64), np.zeros(1)
        self._ok(self.lib.mppi_world_path(self.h, r.ctypes.data, len(r), W.BEHIND_M, float(ahead_m), W.STATION_M, cap, xy.ctypes.data,
                                          hd.ctypes.data, s.ctypes.data, n.ctypes.data, length.ctypes.data))
        k = int(n[0])
        return xy[:k], hd[:k], s[:k], float(length[0])

    def prepare(self, scene, times, keep=None, matched=None):
        """(the dense lane points [P, 2] in lane_points' order, predict_objects' five arrays); keep and matched as
        road.predict_objects'."""
        lanes = scene.get("lanes") or []
        pts = [p for lane in lanes for p in (lane.get("pts") or [])]
        flat = _f64(pts if pts else np.zeros((0, 2)), (2,))
        ends = np.cumsum([len(lane.get("pts") or []) for lane in lanes], dtype=np.int64)
        info = _f64([[float(lane.get("width_m") or W.LANE_WIDTH_DEFAULT_M), bool(lane.get("on_route")), lane.get("kind") == "junction"]
                     for lane in lanes] or np.zeros((0, 3)), (3,))
        rows = [[float(o[i]) for i in range(7)] for o in scene.get("objects") or [] if len(o) >= 8]
        for r, k in zip(rows, keep if keep is not None else [None] * len(rows)):
            r += [-1.0, 0.0] if k is None else [float(k[0]), float(k[1])]
        objs = _f64(rows or np.zeros((0, 9)), (9,))
        times = _f64(times)
        sizes = np.zeros(2, dtype=np.int64)
        self.params[17], self.params[18] = W.curve_rule(scene.get("ego"))
        self._ok(self.lib.mppi_world_prepare(self.h, self.params.ctypes.data, flat.ctypes.data, ends.ctypes.data, len(lanes),
                                             info.ctypes.data, objs.ctypes.data, len(objs), times.ctypes.data, len(times), sizes.ctypes.data))
        n_p, n_h, n_t = int(sizes[0]), int(sizes[1]), len(times)
        xy = np.empty((n_p, 2))
        self._ok(self.lib.mppi_world_lane_points(self.h, xy.ctypes.data))
        cen, yaw, half = np.empty((n_h, n_t, 2)), np.empty((n_h, n_t)), np.empty((n_h, 2))
        owner, speed = np.empty(n_h, dtype=np.int64), np.empty(n_h)
        self._ok(self.lib.mppi_world_objects(self.h, cen.ctypes.data, yaw.ctypes.data, half.ctypes.data, owner.ctypes.data, speed.ctypes.data))
        if matched is not None:
            chunk, q = np.empty(len(objs), dtype=np.int64), np.empty((len(objs), 2))
            self._ok(self.lib.mppi_world_matches(self.h, chunk.ctypes.data, q.ctypes.data))
            matched.extend(None if c < 0 else (int(c), q[o]) for o, c in enumerate(chunk))
        return xy, (cen, yaw, half, owner, speed)

    def stations(self, pf: W.PathFrame, scene, q) -> W.Stations:
        """road.Stations.build for the last prepared scene; q [4, P]: the path frame's (s, d, cos, sin) at the dense
        lane points (float32)."""
        if q.dtype != np.float32 or q.strides[1] != 4:
            q = np.ascontiguousarray(q, dtype=np.float32)
        n = len(pf.s)
        real = np.empty((6, n))
        flags = np.empty((5, n), dtype=np.uint8)
        self._ok(self.lib.mppi_world_stations(self.h, pf.s.ctypes.data, pf.heading.ctypes.data, n, q.ctypes.data, q.strides[0] // 4,
                                              W.speed_cap(scene.get("ego")), -1.0,
                                              real.ctypes.data, flags.ctypes.data))
        b = flags.view(bool)
        return W.Stations(real[0], real[1], real[2], real[3], real[4], b[0], real[5], b[1], b[2], b[3], b[4])

    def tracker_seed(self, params, pf: W.PathFrame, v0, a0, delta0, targets, lines, v_ref, horizon):
        """planner.tracker_seed's [B, horizon, 2]; params in mppi_world.hpp's SeedParams order."""
        par = _f64(params)
        targets, lines, v_ref = _f64(targets), _f64(lines), _f64(v_ref)
        out = np.empty((len(targets), horizon, 2))
        self._ok(self.lib.mppi_world_tracker_seed(self.h, par.ctypes.data, pf.xy.ctypes.data, pf.heading.ctypes.data, pf.s.ctypes.data,
                                                  len(pf.s), targets.ctypes.data, lines.ctypes.data, len(targets), v_ref.ctypes.data,
                                                  float(v0), float(a0), float(delta0), out.ctypes.data))
        return out
