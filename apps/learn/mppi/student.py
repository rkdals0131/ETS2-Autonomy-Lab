"""CPU trajectory proposals for RoadMppi."""
import numpy as np
import torch

from traj import nets, scene, student
from . import planner as P
from .inverse import recover


class StudentProvider(P.SeedProvider):
    label = "student"

    def __init__(self, checkpoint, fit="profile"):
        self.fit = fit
        data = torch.load(checkpoint, map_location="cpu", weights_only=True)
        self.grid = scene.Grid(**data["grid"])
        self.net = nets.from_arch(data["arch"])
        self.net.load_state_dict(data["weights"])
        self.net.eval()
        self.exploration = None
        self.action = None
        self.times = torch.tensor(self.grid.times, dtype=torch.float32)

    @torch.inference_mode()
    def provide(self, ctx):
        d, cfg = ctx["scene"], ctx["cfg"]
        inputs = [torch.as_tensor(x, dtype=torch.float32).unsqueeze(0) for x in student.observation(d, self.grid)]
        self.action = None
        pred, logits = student.predict(self.net, inputs, self.times)
        modes = pred[0].numpy()
        self.modes = ()
        if not np.isfinite(modes).all() or not torch.isfinite(logits).all():
            return []
        self.modes = modes
        pf = ctx["world"]["pf"]
        t = self.grid.times
        clock = np.arange(cfg.horizon) * cfg.dt
        n = int((clock < t[-1]).sum())
        matched = []
        v0 = d["ego"]["v"]
        speeds = np.maximum(0., v0 + cfg.dt*np.cumsum(ctx["seeds"][:, :n, 1], axis=1))
        reach = speeds.sum(axis=1) * cfg.dt
        probabilities = logits[0].softmax(-1)
        if self.exploration is not None:
            self.action = int(torch.multinomial(probabilities, 1, generator=self.exploration).item())
            probabilities.zero_()
            probabilities[self.action] = 1.
        for mode in modes:
            end = mode[-1, :2]
            station = np.linalg.norm(pf.xy-end, axis=1).argmin()
            direction = pf.heading[station]
            lateral = (end-pf.xy[station]) @ [-np.sin(direction), np.cos(direction)]

            def match(i):
                b = ctx["branches"][i]
                return abs(b.target[station] - lateral), abs(reach[i] - pf.s[station])

            branch = min(range(len(ctx["branches"])), key=match)
            matched.append(branch)
        controls = ctx["seeds"][matched]
        if self.fit == "constant":
            accel = ((modes[:, :, 3] - v0) @ t) / np.dot(t, t)
            controls[:, :n, 1] = np.clip(accel[:, None], cfg.accel_min, cfg.accel_max)
        else:
            controls = recover(modes, t, d["ego"], ctx["rig"], cfg, controls)
        return [P.Proposal(u, b, p) for u, b, p in zip(controls, matched, probabilities.tolist()) if p]
