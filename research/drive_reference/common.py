"""Loading the cache of extract.py: frames (the truck), actors (AI traffic) and the drive mode."""
import datetime
import json
import math
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
CACHE = HERE / "cache"
OUT = HERE / "out"

# Truck reference point (/ets2/ground_truth/ego/pose) to the front bumper and the rear of the cab
# (AssistState truck_front_m / truck_rear_m, the same in every recording).
TRUCK_FRONT_M = 4.66
TRUCK_REAR_M = -2.29
# SCS standard semitrailer box: 13.6 m with the kingpin 1.4 m behind its front. The kingpin is
# TrailerConfiguration hook_position_m in the trailer's frame.
TRAILER_LENGTH_M = 13.6
KINGPIN_BEHIND_FRONT_M = 1.4


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def clock(t):
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-4]


class Recording:
    def __init__(self, name):
        self.name = name
        d = np.load(CACHE / f"{name}.npz")
        self.meta = json.loads((CACHE / f"{name}.json").read_text())
        F = d["frames"]
        self.f = {k: F[:, i] for i, k in enumerate(self.meta["frame_fields"])}
        self.t = self.f["t"]
        self.a = {k[3:]: d[k] for k in d.files if k.startswith("tr_")}
        self.barrier_changes = d["barrier_changes"]
        self.barrier_where = d["barrier_where"]
        self.barrier_uid = d["barrier_uid"]
        kinds = self.meta["kinds"]
        self.kind_names = np.asarray(kinds, dtype=object)[self.a["kind"].astype(int)] if len(kinds) else np.full(len(self.a["id"]), "")
        self.mode = self._mode()
        self._actor_class()
        self.frame_start = np.searchsorted(self.a["f"], np.arange(len(self.t)))
        self.frame_end = np.searchsorted(self.a["f"], np.arange(len(self.t)), side="right")
        wheels = self.meta.get("trailer_wheels")
        self.kingpin_x = wheels[2] if wheels else 5.07

    def _mode(self):
        """Per frame: 'assist' (the stack drives: drive state active, no driver input), 'human' (not
        armed, or armed with the driver's steering, throttle or brake), 'stop' (under 0.5 m/s)."""
        f = self.f
        manual = (np.abs(np.nan_to_num(f["steer_manual"])) > .05) | (np.nan_to_num(f["throttle_manual"]) > .05) | \
                 (np.nan_to_num(f["brake_manual"]) > .05)
        active = f["active"] > .5
        mode = np.where(active & ~manual, "assist", "human").astype(object)
        mode[np.nan_to_num(f["speed"]) < .5] = "stop"
        return mode

    def _actor_class(self):
        a = self.a
        kind = self.kind_names
        towed = a["towed_by"]
        is_trailer = np.array([k == "trailer" or k.startswith("trailer.") or k == "parked_trailer" for k in kind]) | (towed > 0)
        is_train = np.array([k.startswith("train") or k.startswith("tram") for k in kind])
        is_parked = np.array([k.startswith("parked") for k in kind])
        is_truck = np.array(["truck" in k for k in kind])
        towing = set(int(v) for v in np.unique(towed[towed > 0]))
        has_trailer = np.array([int(i) in towing for i in a["id"]])
        length = a["length"]
        cls = np.full(len(kind), "car", dtype=object)
        cls[(length >= 5.3) & (length < 8)] = "van"
        cls[length >= 8] = "bus"
        cls[is_truck & has_trailer] = "truck_trailer"
        cls[is_truck & ~has_trailer] = "truck_solo"
        cls[is_trailer] = "trailer"
        cls[is_parked] = "parked"
        cls[is_train] = "train"
        self.cls = cls
        # A vehicle (a car or a tractor) that drives: everything but trailers, trains and parked boxes.
        self.vehicle = ~is_trailer & ~is_train & ~is_parked

    def frame_at(self, t):
        i = int(np.searchsorted(self.t, t))
        if i >= len(self.t):
            return len(self.t) - 1
        if i > 0 and abs(self.t[i - 1] - t) < abs(self.t[i] - t):
            return i - 1
        return i

    def rows(self, fi):
        return slice(self.frame_start[fi], self.frame_end[fi])

    def ego_front(self, fi):
        f = self.f
        return f["x"][fi] + TRUCK_FRONT_M * math.cos(f["yaw"][fi]), f["y"][fi] + TRUCK_FRONT_M * math.sin(f["yaw"][fi])

    def ego_rear(self, fi):
        """The truck's rear end: the trailer's (13.6 m box behind the kingpin) when one is coupled."""
        f = self.f
        if f["trailer"][fi] > .5 and np.isfinite(f["trailer_x"][fi]):
            back = self.kingpin_x + KINGPIN_BEHIND_FRONT_M - TRAILER_LENGTH_M
            return f["trailer_x"][fi] + back * math.cos(f["trailer_yaw"][fi]), f["trailer_y"][fi] + back * math.sin(f["trailer_yaw"][fi])
        return f["x"][fi] + TRUCK_REAR_M * math.cos(f["yaw"][fi]), f["y"][fi] + TRUCK_REAR_M * math.sin(f["yaw"][fi])

    def tracks(self, min_rows=40):
        """Per AI vehicle id: row indices in time order (vehicles only)."""
        a = self.a
        idx = np.nonzero(self.vehicle)[0]
        order = idx[np.lexsort((a["f"][idx], a["id"][idx]))]
        ids = a["id"][order]
        cut = np.nonzero(np.diff(ids))[0] + 1
        out = {}
        for part in np.split(order, cut):
            if len(part) >= min_rows:
                out[int(a["id"][part[0]])] = part
        return out


def names():
    return sorted(p.stem for p in CACHE.glob("*.npz"))


def pct(values, ps=(10, 50, 90)):
    v = np.asarray([x for x in values if x is not None and np.isfinite(x)], float)
    if not len(v):
        return {"n": 0}
    out = {"n": int(len(v))}
    out.update({f"p{p}": round(float(np.percentile(v, p)), 2) for p in ps})
    return out
