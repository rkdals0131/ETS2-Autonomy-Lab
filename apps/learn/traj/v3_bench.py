"""Step 0 synthetic probe, or the full v3 policy on a packed C7 validation scene."""
import argparse
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import torch
from torch import nn
import torch.nn.functional as F

from bev.agent_net import CrossAttnLayer, RelAttn, nearest, rel_edges
from mppi import planner as P
from .v3_teacher import total_score


D, K, N, M, T = 128, 16, 12, 3, 16


class Dummy(nn.Module):
    """Batch one, all actors present. FP16 attention, FP32 poses and articulated rollout."""
    def __init__(self):
        super().__init__()
        self.inputs = nn.ModuleList(nn.Linear(n, D) for n in (50+80, 10, 55+12, 110+10, 12))
        self.edge = nn.Linear(5, D)
        self.scene = nn.ModuleList(nn.ModuleList(RelAttn(D) for _ in range(3)) for _ in range(4))
        self.queries = nn.Parameter(torch.randn(1, K, D))
        self.cross, self.modes = CrossAttnLayer(D), CrossAttnLayer(D)
        self.knots = nn.Linear(D, 16)
        self.path = nn.Linear(T * 4, D)
        self.reaction = nn.ModuleList(RelAttn(D) for _ in range(2))
        self.future = nn.Linear(D, M * (T * 6 + 1))
        self.rank = CrossAttnLayer(D)
        self.head = nn.Linear(D + 4, 9)
        self.cfg = P.Config()
        self.rig = P.R.RigModel(hitch_offset_m=.508, trailer_wheelbase_m=7.19,
                                second_offset_m=1.33, second_wheelbase_m=7.92)
        # Metres from each kingpin, using the B-double geometry from planner.warm_scenes.
        self.register_buffer("offsets", torch.tensor([2.1, -5.06, .2, -5.24]))

    def edges(self, target, source, k):
        dist, idx = nearest((target[:, None, :2]-source[None, :, :2]).square().sum(-1), k)
        return idx, self.edge(rel_edges(target[None], source[idx][None]).half()), torch.isfinite(dist)[None]

    @staticmethod
    def attend(layer, x, context, edges):
        idx, bias, mask = edges
        return layer(x[:, :, None], context[:, idx] + bias, mask)[:, :, 0]

    def forward(self, ego, rig, cars, lanes, signals, poses, init):
        tokens = [layer(x) for layer, x in zip(self.inputs, (ego, rig, cars, lanes, signals))]
        actors, roads = torch.cat(tokens[:3], 1), torch.cat(tokens[3:], 1)
        a, b = poses[:37], poses[37:]
        am, mm, aa = self.edges(a, b, 16), self.edges(b, b, 8), self.edges(a, a, 12)
        for to_map, map_self, interact in self.scene:
            actors = self.attend(to_map, actors, roads, am)
            roads = self.attend(map_self, roads, roads, mm)
            actors = self.attend(interact, actors, actors, aa)
        scene = torch.cat((actors, roads), 1)
        modes = self.cross(self.queries, scene)
        modes = self.modes(modes, modes)
        # Proxy decoder. The two knot channels drive steering rate and acceleration.
        knots = self.knots(modes).view(K, 8, 2).float()
        u = F.interpolate(knots.transpose(1, 2), 80, mode="linear", align_corners=True).transpose(1, 2)
        states, v, _, angle = P.rollout(self.cfg, self.rig, init[:5], init[5:], u, True)
        traj = torch.cat((states[..., :3], v[..., None]), -1)
        plan = self.path(traj[:, 4::5].reshape(1, K, -1).half())
        # Each candidate conditions twelve actors on the plan, neighbours and local road context.
        idx = nearest(a[5:, :2].square().sum(-1), N)[1] + 5
        queries = actors[:, idx].expand(K, -1, -1) + plan.transpose(0, 1)
        context = torch.cat((actors[:, aa[0][idx]] + aa[1][:, idx],
                             roads[:, am[0][idx]] + am[1][:, idx]), 2)
        mask = torch.cat((aa[2][:, idx], am[2][:, idx]), 2).expand(K, -1, -1)
        for layer in self.reaction:
            queries = layer(queries[:, :, None], context.expand(K, -1, -1, -1), mask)[:, :, 0]
        pred = self.future(queries).reshape(K, N, M, -1).float()
        prob = pred[..., -1].softmax(-1)
        xy = pred[..., :-1].reshape(K, N, M, T, 6)[..., :2] + a[idx, None, None, :2]
        # Sample the tractor, lead, chassis and rear trailer at the same times as traffic.
        m = self.rig
        offsets = self.offsets.float()
        centers, _, _ = P.R.body_centres(states[:, 4::5], offsets[:1], offsets[1:3],
                                         offsets[3:], m.hitch_offset_m, m.trailer_wheelbase_m,
                                         m.second_offset_m, m.second_wheelbase_m)
        gap = (centers[:, None, None] - xy[..., None, :]).square().sum(-1).amin((-1, -2)).sqrt()
        features = torch.stack((gap.amin((1, 2)), (gap * prob).sum(2).amin(1),
                                v.mean(1), angle.abs().amax(1)), -1)
        h = self.rank(modes + plan, scene)[0]
        y = self.head(torch.cat((h, features.half()), -1)).float().sigmoid()
        choice = total_score(y[:, :4], y[:, 4:8]).argmax().reshape(1)
        ctrl = torch.stack((angle/P.WHEEL_PER_APPLIED, u[..., 1].clamp(self.cfg.accel_min, self.cfg.accel_max)), -1)
        return torch.cat((traj, ctrl), -1).index_select(0, choice)


def used_mib():
    return int(subprocess.check_output(["nvidia-smi", "-i", "0", "--query-gpu=memory.used",
                                        "--format=csv,noheader,nounits"], text=True).strip())


@torch.inference_mode()
def benchmark(steps, checkpoint=None, sample=None):
    torch.manual_seed(0)
    if checkpoint:
        from .v3 import V3, load_stage12_r0
        from .v3_driver import V3Driver
        from .v3_recordings import split, ROOT
        from .v3_obs import P0_SHAPES, observe
        if sample is None or split(sample.stem) != "val":
            raise ValueError("Use a packed validation recording with --sample")
        with np.load(sample) as data:
            index = data["agents"][:, :, -1, 6].sum(1).argmax()
            stamp = data["arrival"][index]
            packed = {k: data[k][index].copy() for k in P0_SHAPES}
        with (ROOT/"game"/sample.stem/"samples.jsonl").open(encoding="utf8") as source:
            raw = next(row for row in map(json.loads, source) if row["log_time"] == stamp)
        obs, _ = observe(raw)
        obs.update(packed)
        model = V3()
        weights = torch.load(checkpoint, weights_only=True, map_location="cpu")
        if any(k.startswith("proposal.") for k in weights["model"]):
            load_stage12_r0(model, weights)
            scope = "V3"
        else:
            model.load_p0(weights)
            scope = "P0 인코더와 예측기, 초기 제안·채점 가중치"
        scope += f", {sample.stem} {index}번 장면, 준비한 CPU 입력부터 제어열 반환까지"
        before = used_mib()
        driver = V3Driver(model)
        driver.capture()

        def run():
            driver.infer(obs)
    else:
        model = Dummy()
        host = [torch.randn(1, count, dim, dtype=torch.float16) for count, dim in
                ((1, 130), (4, 10), (32, 67), (96, 120), (24, 12))]
        host += [torch.randn(157, 3), torch.tensor([0., 0., 0., 0., 0., 0., 12., 0.])]
        host[-2][:, :2] *= 50
        scope = "synthetic packed CPU inputs to selected CPU trajectory and controls"
        before = used_mib()
        net = model.half().cuda().eval()
        inputs = [x.cuda() for x in host]
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(3):
                net(*inputs)
        stream.synchronize()
        graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(graph, stream=stream):
            output = net(*inputs)
        graph.replay()
        if not output.isfinite().all().item():
            raise ArithmeticError("nonfinite trajectory")

        def run():
            for dst, src in zip(inputs, host):
                dst.copy_(src)
            graph.replay()
            output.cpu()

    run()
    usage = [used_mib()]
    ms = []
    for i in range(steps):
        start = time.perf_counter()
        run()
        ms.append(1000 * (time.perf_counter() - start))
        if (i+1) % 10 == 0:
            usage.append(used_mib())
        time.sleep(max(0., .1 - (time.perf_counter() - start)))
    return dict(scope=scope,
                gpu=torch.cuda.get_device_name(), params=sum(p.numel() for p in model.parameters()),
                steps=steps, device_before_mib=before, device_peak_sample_mib=max(usage),
                device_delta_mib=max(usage)-before, allocated_mib=torch.cuda.max_memory_allocated()/2**20,
                reserved_mib=torch.cuda.max_memory_reserved()/2**20,
                p99_ms=float(np.percentile(ms, 99)), max_ms=max(ms))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=600, help="10 Hz calls after graph capture and warmup")
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--sample", type=Path)
    args = parser.parse_args()
    print(json.dumps(benchmark(args.steps, args.checkpoint, args.sample), indent=2))
