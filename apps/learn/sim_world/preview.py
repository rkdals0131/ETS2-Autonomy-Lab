"""Bounded policy sample snapshots for Foxglove."""
from concurrent.futures import ThreadPoolExecutor
import gzip
import json
import sys

import numpy as np
import torch

from .rig import second_axle_pose, trailer_axle_pose


class Preview:
    def __init__(self, pipe=None, log=None):
        self.pipe = pipe
        self.log = gzip.open(log, "wb") if log else None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.last = -np.inf
        self.host = None
        self.sent = 0
        self.dropped = 0

    def due(self, scene):
        if self.log is None and not scene.get("show_samples"):
            return False
        t = scene["t"]
        if 0 <= t - self.last < .2 - 1e-6:
            return False
        if self.pending is not None and not self.pending.done():
            self.dropped += 1
            return False
        self.last = t
        return True

    def offer(self, scene, planner, states, total, hit, winner, trailer):
        stride = max(1, (len(states) + 47) // 48)
        paths = states[::stride, 1::2]
        selected = torch.index_select(states, 0, winner.reshape(1))[:, 1::2]
        rows = torch.cat((paths, selected), 0)
        points = rows[:, :, :2]
        if trailer:
            axle = (second_axle_pose if planner.m.second_wheelbase_m else trailer_axle_pose)(selected, planner.m)
            points = torch.cat((points, axle[:, :, :2]), 0)
        proposals = next((p.modes for p in planner.providers if hasattr(p, "modes")), ())
        self.send(scene, total[::stride], hit[::stride], points, trailer, proposals)

    @torch.inference_mode()
    def offer_scored(self, scene, paths, scores, chosen):
        """The learned driver's candidates [K, T, 2+]; a zero score is a rejected one. chosen: [T, 2+], the driven path."""
        points = torch.cat((paths[:, 1::2, :2], chosen[None, 1::2, :2].to(paths)), 0)
        self.send(scene, -scores, scores == 0, points, False, ())

    def send(self, scene, costs, hits, points, trailer, proposals):
        n = len(costs)
        data = torch.cat((costs.float(), hits.float(), points.float().flatten()))
        if self.host is None or self.host.shape != data.shape:
            self.host = torch.empty_like(data, device="cpu", pin_memory=data.is_cuda)
        self.host.copy_(data, non_blocking=True)
        ready = torch.cuda.current_stream(data.device).record_event() if data.is_cuda else None
        self.pending = self.worker.submit(self.write, ready, scene.get("pose"), scene["t"], n, trailer, proposals)

    def write(self, ready, pose, t, n, trailer, proposals):
        try:
            if ready is not None:
                ready.synchronize()
            values = self.host.numpy()
            costs, hits = values[:n], values[n:2*n]
            xy = values[2*n:].reshape(n+1+int(trailer), -1, 2)
            paths = []

            def add(kind, points):
                paths.append({"kind": kind, "xy": [[0., 0.]] + points.astype(float).round(2).tolist()})

            for i in range(n):
                kind = "collision" if hits[i] else "costly" if costs[i] == costs.max() else "sample"
                add(kind, xy[i])
            add("best", xy[n])
            if trailer:
                paths.append({"kind": "trailer", "xy": xy[-1].astype(float).round(2).tolist()})
            for mode in proposals:
                add("student", mode[:, :2])
            payload = json.dumps(dict(pose=pose, t=t, paths=paths), separators=(",", ":"), allow_nan=False).encode()
            if self.log:
                self.log.write(payload+b"\n")
            if self.pipe:
                with open(self.pipe, "wb", buffering=0) as stream:
                    stream.write(payload)
            self.sent += 1
        except (ValueError, OSError, RuntimeError) as error:
            if not self.dropped:
                print(f"policy preview dropped: {error}", file=sys.stderr)
            self.dropped += 1

    def close(self):
        self.worker.shutdown()
        if self.log:
            self.log.close()
