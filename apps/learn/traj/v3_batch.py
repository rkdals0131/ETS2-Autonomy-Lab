"""도시 SIL의 고정 크기 CUDA 그래프. 제어·계획·관측 이력은 각 CitySim 슬롯에 남긴다."""
from dataclasses import dataclass
import math
import time

import numpy as np
import torch
from torch.overrides import TorchFunctionMode

from mppi import planner as P
from .v3 import K, N, RIG, V3, load_stage12_r0, take
from .v3_obs import SHAPES


WIDTH = sum(math.prod(s) for s in SHAPES.values())


def views(buffer, shapes=SHAPES):
    """장면별 연속 메모리의 복사 없는 텐서 뷰. Python 대조 시험도 같은 경계를 읽는다."""
    result = {}
    start = 0
    for key, shape in shapes.items():
        end = start + math.prod(shape)
        result[key] = buffer[:, start:end].reshape(len(buffer), *shape)
        start = end
    return result


class _BatchLinear(torch.nn.Module):
    """배치 크기에 따라 cuBLAS가 다른 누산 순서를 고르는 선형층에서 장면별 행 크기를 보존한다."""

    def __init__(self, layer):
        super().__init__()
        self.weight = layer.weight
        self.bias = layer.bias

    def forward(self, x):
        if len(x) == 1:
            return torch.nn.functional.linear(x, self.weight, self.bias)
        if x.ndim == 2 or self.weight.size(0) == 1:
            # 자차 토큰과 단일 값 출력은 배포 경로와 같은 장면별 연산을 그래프에 기록한다.
            return torch.cat([torch.nn.functional.linear(row, self.weight, self.bias) for row in x.split(1)])
        w = self.weight.T.expand(len(x), -1, -1)
        return torch.baddbmm(self.bias, x.flatten(1, -2), w).view(*x.shape[:-1], -1)


def _batch_linears(net):
    for name in ("encoder.ego.0", "encoder.ego.3", "encoder.edge", "world.edge",
                 "world.head.3", "scorer.phys_head.2", "scorer.scene_head.2", "scorer.value_head.2"):
        net.set_submodule(name, _BatchLinear(net.get_submodule(name)))


class _SceneReductions(TorchFunctionMode):
    """CUDA 그래프를 기록할 때만 단건과 같은 크기로 누산한다. 재생 중에는 Python 호출이 없다."""

    def __torch_function__(self, func, types, args=(), kwargs=None):
        kw = kwargs or {}
        if func is torch.einsum:
            spec, q, kv = args
            # 관계 어텐션의 자차·차체·교통 37개 토큰은 두 장면부터 누산 순서가 달라진다.
            if q.ndim == 5 and q.size(1) == 37:
                return torch.cat([func(spec, a, b) for a, b in zip(q.split(1), kv.split(1))])
        if func in (torch.Tensor.matmul, torch.Tensor.cumsum, torch.cumsum):
            x = args[0]
            if x.ndim == 2 and x.size(1) == 80 and x.size(0) > K:
                return torch.cat([func(row, *args[1:], **kw) for row in x.split(K)])
            if x.ndim == 3 and x.shape[1:] == (K, 80):
                return torch.cat([func(row, *args[1:], **kw) for row in x.split(1)])
        return func(*args, **kw)


def _lever(traj, corridor, previous, last_intent, all_zero):
    """V3Driver.lane_lever와 같은 5초 예측 구간과 0.5초 연속 진입 조건을 적용한다."""
    xy = traj[:, :50, :2]
    delta = xy[:, :, None] - corridor[:, None, :, :2]
    at = take(corridor, delta.square().sum(-1).argmin(-1))
    dx, dy = (xy-at[..., :2]).unbind(-1)
    offset = dy*at[..., 2] - dx*at[..., 3]
    width = at[..., 5]
    target = torch.where(offset > 0, at[..., 8], at[..., 9])
    inside = (offset.abs() > width/2) & ((offset-target).abs() < width/4)
    side = torch.where(inside, -offset.sign(), 0.)
    hits = side.unfold(1, 5, 1).sum(-1).abs() == 5
    first = hits.int().argmax(1)
    requested = torch.where(hits.any(1), take(side, first), 0.)
    now, w = offset[:, 0], width[:, 0]
    adjacent = torch.where(previous < 0, at[:, 0, 8], at[:, 0, 9])
    keep = (previous*now < 0) & (previous*adjacent < 0) & (now.abs() < adjacent.abs()-w/4)
    intent = torch.where(now.abs() >= w/2, torch.where(keep, previous, 0.), requested)
    intent = intent.masked_fill(all_zero, 0.)
    lever = torch.where(intent == last_intent, intent, previous)
    return lever.masked_fill(all_zero | (previous*intent < 0), 0.), intent


def _stop(speed, wheel):
    """배포 경로의 전 후보 탈락 시 정지 궤적과 조향 유지. 계산 중에는 원본 정밀도를 유지한다."""
    v = speed[:, None].clamp_min(0)
    t = torch.minimum(torch.arange(1, 81, device=v.device, dtype=v.dtype)*.1, v/4.)
    distance = t*(v-2*t)
    yaw = distance*wheel[:, None].tan()/RIG.wheelbase_m
    arc = distance*torch.sinc(yaw/(2*math.pi))
    traj = torch.stack((arc*(yaw/2).cos(), arc*(yaw/2).sin(), yaw, (v-4*t).clamp_min(0)), -1)
    ctrl = torch.stack((wheel/P.WHEEL_PER_APPLIED, torch.full_like(wheel, -4.)), -1)
    return traj.float(), ctrl[:, None].float()


# 결과는 배열별로 이어 붙여 한 번만 전송한다. 앞 n행은 별도 변환 없이 DLL에 전달한다.
_OUTPUTS = dict(traj=(80, 4), controls=(80, 2), scores=(K,), heads=(K, 9), zero_mask=(K,),
                ids=(N,), choice=(), all_zero=(), lever=(), intent=())


def _output(result, obs, state, audit):
    speed, wheel, prev, intent, valid = state.unbind(1)
    scores, heads = result["scores"], result["heads"]
    zero = ~scores.bool().any(1)
    stop, brake = _stop(speed, wheel)
    traj = torch.where(zero[:, None, None], stop, result["traj"][..., :4])
    controls = torch.where(zero[:, None, None], brake, result["selected_controls"])
    lever, intent = _lever(traj, obs["corridor"], prev.float(), intent.float(), zero)
    a, b, c, d = (heads[..., :4] == 0).unbind(-1)
    mask = a.int() + 2*b.int() + 4*c.int() + 8*d.int()
    ids = result["ids"].masked_fill(~result["active"], -1)
    tensors = (traj, controls, scores, heads, mask, ids, result["choice"].masked_fill(zero | ~valid.bool(), -1), zero, lever, intent)
    if audit:
        tensors += (result["controls"],)
    # 패딩 행은 반환하거나 슬롯에 제출하지 않는다.
    return torch.cat([x.float().flatten() for x in tensors])


@dataclass
class Actions:
    """다음 replay까지 유효한 CPU 결과. submit은 연속 배열을 한 번에 넘긴다."""
    traj: np.ndarray
    controls: np.ndarray
    scores: np.ndarray
    heads: np.ndarray
    zero_mask: np.ndarray
    ids: np.ndarray
    choice: np.ndarray
    all_zero: np.ndarray
    lever: np.ndarray
    intent: np.ndarray
    commands: np.ndarray | None = None

    def submit(self, pool):
        pool.submit_actions(self.traj, self.controls, self.lever, self.all_zero, self.intent)


class V3Batch:
    """입력 행 순서와 독립적인 고정 배치. 요청 이력과 레버는 풀에서 읽고 제출한 뒤에만 갱신한다."""

    def __init__(self, checkpoint, size, hybrid=False, value_weight=None, audit=False):
        self.audit = audit
        self.hybrid = hybrid
        self.value_weight = value_weight
        self.size = size
        self.net = V3()
        load_stage12_r0(self.net, torch.load(checkpoint, map_location="cpu", weights_only=True))
        self.net.half().cuda().eval()
        if size > 1:
            _batch_linears(self.net)
        self.graph = None
        self.host = torch.empty((WIDTH+10)*size, dtype=torch.float32, pin_memory=True)
        self.input = torch.empty_like(self.host, device="cuda")
        end = WIDTH*size
        self.rows = self.host[:end].view(size, WIDTH).numpy()
        self.state = self.host[end:].view(torch.float64).view(size, 5).numpy()
        self.obs = views(self.input[:end].view(size, WIDTH))
        self.context = self.input[end:].view(torch.float64).view(size, 5)
        self.events = [torch.cuda.Event(enable_timing=True) for _ in range(4)]
        self.capture_s = 0.

    def _forward(self):
        with _SceneReductions():
            result = self.net(self.obs, hybrid=self.hybrid, value_weight=self.value_weight, empty=False)
        return _output(result, self.obs, self.context, self.audit)

    @torch.inference_mode()
    def _capture(self):
        start = time.perf_counter()
        self.input.copy_(self.host, non_blocking=True)
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(3):
                self._forward()
        stream.synchronize()
        self.graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(self.graph, stream=stream):
            self.out = self._forward()
        self.response = torch.empty_like(self.out, device="cpu", pin_memory=True)
        self.arrays = {}
        start_col = 0
        outputs = dict(_OUTPUTS, commands=(K, 80, 2)) if self.audit else _OUTPUTS
        for key, shape in outputs.items():
            end = start_col + self.size*math.prod(shape)
            self.arrays[key] = self.response[start_col:end].view(self.size, *shape).numpy()
            start_col = end
        self.capture_s = time.perf_counter()-start

    def pack(self, pool):
        pool.pack(self.rows)
        for i in range(pool.count):
            row = pool.rows[i]
            if bool(row.hybrid) != self.hybrid:
                raise ValueError("풀과 V3 추론기의 RAW 또는 Hybrid 설정이 다릅니다.")
            fresh = 0 < row.t-row.previous_time <= .3
            self.state[i] = (row.v, row.steer, row.lever if fresh else 0, row.intent if fresh else 0, 1)

    @torch.inference_mode()
    def enqueue(self, count):
        """현재 풀의 복사와 추론을 제출한다. collect 전에 같은 버퍼를 다시 채우면 안 된다."""
        if not 0 < count <= self.size:
            raise ValueError("활성 환경 수가 배치 범위를 벗어났습니다.")
        if count < self.size:
            self.state[count:] = 0
            self.rows[count:] = self.rows[0]
        if self.graph is None:
            self._capture()
        a, b, c, d = self.events
        a.record()
        self.input.copy_(self.host, non_blocking=True)
        b.record()
        self.graph.replay()
        c.record()
        self.response.copy_(self.out, non_blocking=True)
        d.record()
        self.active = count

    @torch.inference_mode()
    def collect(self):
        """다른 풀의 C++ 주기를 진행한 뒤 이 풀의 결과만 기다린다."""
        count = self.active
        self.events[-1].synchronize()
        if not np.isfinite(self.response.numpy()).all():
            raise ArithmeticError("V3 배치 출력에 유한하지 않은 값이 있습니다.")
        result = {k: v[:count] for k, v in self.arrays.items()}
        for key in ("choice", "ids", "lever", "intent"):
            result[key] = result[key].astype(np.int32)
        for key in ("all_zero", "zero_mask"):
            result[key] = result[key].astype(np.uint8)
        return Actions(**result)

    def infer(self, count):
        self.enqueue(count)
        return self.collect()

    def timings_ms(self):
        a, b, c, d = self.events
        return a.elapsed_time(b), b.elapsed_time(c), c.elapsed_time(d)

    def solve(self, pool):
        self.pack(pool)
        return self.infer(pool.count)
