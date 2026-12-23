"""V3의 실게임·배치 SIL·오프라인 추론. 한 호출당 CUDA 그래프를 한 번 재생한다."""
import base64
from dataclasses import dataclass
import hashlib
from pathlib import Path
import math
import time

import numpy as np
import torch

from mppi import planner as P, road
from . import road_teacher, scorer, v3, v3_teacher as teacher
from .cruise import RoadDemand, driving, required_lanes
from .scene import tracking_answer
from .v3 import K, N, RIG, V3, load_stage12_r0, take
from .v3_road_data import decision_metrics
from .v3_obs import DRIVING_WIDTH, History, WIDTH, observe, views


def measured_edge(scene, w):
    """Current measured footprint against Step 0 road edges, independent of predicted paths."""
    arrays = scorer.scoring_inputs(scene, teacher.GRID)
    center, yaw, half = scorer.ego_boxes(np.zeros((1, 1, 4)), [0.], arrays)
    c, s = np.cos(yaw), np.sin(yaw)
    front = np.stack((c, s), -1)*half[:, :1]
    side = np.stack((-s, c), -1)*half[:, 1:]
    corners = np.stack([center+i*front+j*side for i in (-1, 1) for j in (-1, 1)], -2)
    station, offset, *_ = road_teacher.project(w.pf, corners)
    idx = np.rint((station-w.pf.s[0])/road.STATION_M).astype(int).clip(0, len(w.pf.s)-1)
    return float(np.maximum(offset-w.st.edge_left[idx], w.st.edge_right[idx]-offset).max(initial=0.))


def audit_metrics(w, labels, traj, choice):
    """배포와 배치 진단 모두에서 선택이 끝난 후보를 같은 교사 기준으로 집계한다."""
    safe = labels.safety[-K:]
    metrics = decision_metrics(safe, labels.score[-K:], choice)
    _, offset, *_ = road_teacher.project(w.pf, traj[:, :2])
    return dict(**metrics, legal=metrics["strict_legal"], available=int((safe >= 1.).all(-1).sum()), safety=safe[choice].tolist(),
                teacher_scores=labels.score[-K:].tolist(), lateral_8s=float(offset[-1]),
                observed_m=float(w.end), goal_m=None if not np.isfinite(w.goal) else float(w.goal))


def lane_lever(traj, corridor, previous, *, sustain=False):
    """새 요청은 옆 차로 중심에 0.5초 이상 진입해야 한다. 점등 뒤에는 같은 차로 진입을 확인한다."""
    xy = traj[:, :50, :2]
    if xy.size(1) < 5:
        return torch.zeros_like(previous)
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
    if sustain:
        # Braking shortens the predicted move. A previously signalled truck
        # still entering the same adjacent lane need not reach its centre.
        # Require the last half second across the divider, not a brief touch.
        entering = ((target*previous[:, None] < 0) & (offset*previous[:, None] < 0)
                    & ((offset-target).abs() < width/2) & (offset.abs() > width/2))
        requested = torch.where((requested == 0) & entering[:, -5:].all(-1), previous, requested)
    now, w = offset[:, 0], width[:, 0]
    adjacent = torch.where(previous < 0, at[:, 0, 8], at[:, 0, 9])
    keep = (previous*now < 0) & (previous*adjacent < 0) & (now.abs() < adjacent.abs()-w/4)
    return torch.where(now.abs() >= w/2, torch.where(keep, previous, 0.), requested)


def lane_signals(traj, corridor, previous, intent, zero, speed, *, sustain=True, required=None):
    """Use the same two-frame confirmation in deployment and fixed-candidate branches.

    required: the lanes the route needs crossed now, positive to the right.
    """
    request = lane_lever(traj, corridor, previous, sustain=sustain)
    if required is not None:
        required, lanes = required.sign(), required.abs()
        # Waiting in the lane for a gap keeps the signal of a required change.
        # The trajectory still decides when to move across.
        adjacent = torch.where(previous < 0, corridor[:, 30, 8], corridor[:, 30, 9])
        waiting = (request == 0) & (previous != 0) & (previous == required) & (adjacent != 0)
        request = torch.where(waiting, previous, request)
        # Signal early enough to move as soon as the required lane opens.
        side = torch.where((required > 0)[:, None], corridor[..., 9], corridor[..., 8]).abs()
        opens = (side >= .5*corridor[..., 5]) & (side <= 1.6*corridor[..., 5]) & (corridor[..., 4] >= 0) & (corridor[..., 14] > 0)
        # An earlier branch leaves the route. The lanes on the way to a farther one are not marked.
        opens &= (torch.where((required > 0)[:, None], corridor[..., 12], corridor[..., 11]) > 0) | (lanes > 1)[:, None]
        first = corridor[..., 4].masked_fill(~opens, torch.inf).amin(-1)
        early = (request == 0) & (required != 0) & (first < SIGNAL_LEAD_S*speed)
        request = torch.where(early, required, request)
    request = request.masked_fill(zero, 0.)
    lever = torch.where(request == intent, request, previous).masked_fill(zero | (previous*request < 0), 0.)
    return lever, request


# 후보가 모두 탈락하면 직전 요청에서 이 변화율로 제동을 키운다.
STOP_JERK = 8.
# 부드러운 정지가 끝나는 1.5초.
STOP_STEPS = 15
# 필요한 차로가 이 시간 안에 열리면 미리 점등한다.
SIGNAL_LEAD_S = 4.


def _needed_brake(o, speed):
    """앞의 차량이나 정지선에 닿기 전에 멈추는 데 필요한 감속도."""
    actors, size = o["agents"][:, :, -1], o["agent_attr"]
    c, s = actors[..., 2].abs(), actors[..., 3].abs()
    gap = actors[..., 0]-.5*(c*size[..., 0]+s*size[..., 1])-scorer.EGO_FRONT_M
    across = (actors[..., 1].abs() < .5*(s*size[..., 0]+c*size[..., 1]+scorer.EGO_WIDTH_M)) & (actors[..., 6] > 0) & (gap > -scorer.EGO_FRONT_M)
    closing = (speed[:, None]-actors[..., 2]*actors[..., 4]).relu()
    need = (closing.square()/(2*(gap-.1).clamp_min(.1))).masked_fill(~across, 0.).amax(1)
    line = o["corridor_meta"][:, 1]
    return need.maximum((speed.square()/(2*(line-.1).clamp_min(.1))).masked_fill(line < 0, 0.))


def _stop(speed, wheel, last, needed):
    """배포 경로의 전 후보 탈락 시 정지 궤적과 조향 유지. 계산 중에는 원본 정밀도를 유지한다."""
    v = speed[:, None].clamp_min(0)
    k = torch.arange(1, 81, device=v.device, dtype=v.dtype)*.1
    last = last[:, None].to(v.dtype).clamp(-4., 0.)
    # 4 m/s 아래에서는 약 1초에 멈추는 제동이면 된다. 이미 더 세게 밟고 있으면 유지한다.
    acc = (last-STOP_JERK*k).maximum(last.minimum(-v.clamp(1., 4.)))
    acc = acc.minimum(-needed[:, None].to(v.dtype).clamp_max(4.))
    after = (v+acc.cumsum(1)*.1).clamp_min(0.)
    distance = (after+torch.cat((v, after[:, :-1]), 1)).cumsum(1)*.05
    yaw = distance*wheel[:, None].tan()/RIG.wheelbase_m
    arc = distance*torch.sinc(yaw/(2*math.pi))
    traj = torch.stack((arc*(yaw/2).cos(), arc*(yaw/2).sin(), yaw, after), -1)
    ctrl = torch.stack(((wheel/P.WHEEL_PER_APPLIED)[:, None].expand_as(acc), acc), -1)
    return traj.float(), ctrl.float()


def _emergency_stop(o, speed, wheel):
    """부드럽게 멈추는 동안 주변 차에 닿으면 가장 센 제동으로 멈춘다."""
    last, needed = driving(o)[3][:, 0], _needed_brake(o, speed.float())
    traj, _ = _stop(speed, wheel, last, needed)
    bodies = torch.atan2(o["rig_bodies"][..., 3], o["rig_bodies"][..., 2])
    hitch = traj[..., 2]-bodies[:, 1:2]
    second = (bodies[:, 1:2]-bodies[:, 3:4]).expand_as(hitch)
    moving = torch.cat((traj, hitch[..., None], second[..., None]), -1)[:, None, :STOP_STEPS]
    touches = v3.slow_contact(o, moving)[:, 0]
    return _stop(speed, wheel, last, torch.where(touches, 4., needed))


# 결과는 배열별로 이어 붙여 한 번만 전송한다. 앞 n행은 별도 변환 없이 DLL에 전달한다.
_OUTPUTS = dict(traj=(80, 4), controls=(80, 2), scores=(K,), heads=(K, 9), zero_mask=(K,),
                ids=(N,), choice=(), all_zero=(), lever=(), intent=(), commands=(K, 80, 2))


def _output(result, obs, state, commands=True):
    speed, wheel, prev, intent, valid = state.unbind(1)
    scores, heads = result["scores"], result["heads"]
    zero = ~scores.bool().any(1)
    stop, brake = _emergency_stop(obs, speed, wheel)
    traj = torch.where(zero[:, None, None], stop, result["traj"][..., :4])
    controls = torch.where(zero[:, None, None], brake, result["selected_controls"])
    previous = prev.float()
    required = required_lanes(obs)[:, 0] if "cruise" in obs else None
    lever, request = lane_signals(traj, obs["corridor"], previous, intent, zero, speed.float(), sustain="cruise" in obs, required=required)
    a, b, c, d = (heads[..., :4] == 0).unbind(-1)
    mask = a.int() + 2*b.int() + 4*c.int() + 8*d.int()
    ids = result["ids"].masked_fill(~result["active"], -1)
    tensors = (traj, controls, scores, heads, mask, ids, result["choice"].masked_fill(zero | ~valid.bool(), -1), zero, lever, request)
    if commands:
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

    def answer(self, scene, i):
        answer = tracking_answer(scene, self.traj[i])
        steer, accel = self.controls[i].T
        answer.update(lever=int(self.lever[i]), intent=int(self.intent[i]),
                      controls=dict(dt=.1, steer=np.append(steer, steer[-1]).tolist(), accel=accel.tolist()))
        return answer

    def metrics(self, keys, i, hybrid, observe_ms, infer_ms, architecture="v3"):
        choice = int(self.choice[i])
        zero = bool(self.all_zero[i])
        terms = [] if zero else self.heads[i, choice].tolist()
        return dict(observe_ms=observe_ms, infer_ms=infer_ms, inference_ms=observe_ms+infer_ms,
                    relevant_ids=[str(keys[j]) for j in self.ids[i] if j >= 0],
                    # The ROS/CityVec branch identifies the shared control protocol.
                    branch="v3-hybrid" if hybrid else "v3-raw", architecture=architecture,
                    choice=choice, scores=self.scores[i].tolist(),
                    lever=int(self.lever[i]), choice_terms=dict(safety=terms[:4], quality=terms[4:],
                                                              all_zero=zero, zero_mask=self.zero_mask[i].tolist()))


class DriveDemand(RoadDemand):
    def requests(self, o, limits, residual):
        requests = super().requests(o, limits, residual)
        ref = o["corridor"]
        end = o["corridor_meta"][:, :1]
        v = self.speed
        self.short_horizon = ((v.square() > 2*v3.CFG.stop_decel*(end-scorer.EGO_FRONT_M))
                              & (self.line > end) & (v > self.target))
        # Keep the last, centreline braking proposal on the achievable speed
        # envelope, which already includes upcoming curves and speed limits.
        s = torch.zeros_like(v)
        commands = []
        for _ in range(8):
            cap = v3.interpolate(ref[..., 13], v3.station(ref, s+v))
            cruise = self.target.maximum(v-v3.CFG.stop_decel)
            acc = (cap.minimum(cruise)-v).clamp(v3.CFG.accel_min, 0.)
            commands.append(acc)
            s = s+v+.5*acc
            v = v+acc
        brake = torch.cat(commands, 1)
        # Retain the stronger centreline anchor if the gentler trajectory
        # runs wide. Both pass through the normal tracker and physical checks.
        strong = brake.minimum(limits[:, :1])
        first = torch.where(self.short_horizon, strong[:, :1], self.first[:, 0])
        self.first = torch.cat((first[:, None], self.first[:, 1:]), 1)
        return torch.cat((torch.where(self.short_horizon, strong, requests[:, 0])[:, None],
                          requests[:, 1:-1],
                          torch.where(self.short_horizon, brake, requests[:, -1])[:, None]), 1)


class FrozenV3(V3):
    """Keep the V3 neural feature distribution, with continuous physical limits."""
    cruise = False

    def forward(self, o, hybrid=False, value_weight=None, empty=False):
        c = o["corridor"]
        half = .5*c[..., 5]
        left, right = half+c[..., 8], c[..., 9]-half
        # Invert the midpoint of the symmetric taper for the checkpoint's
        # discrete junction feature only. Never modify the shared observation.
        room = (c[..., 6]-left >= road.JUNCTION_ROOM_M/2)*road.JUNCTION_ROOM_M
        prior = torch.cat((c[..., :6], (left+room)[..., None], (right-room)[..., None], c[..., 8:]), -1)
        demand = None
        if self.cruise:
            demand = DriveDemand(o) if hybrid else RoadDemand(o)
        result = super().forward(dict(o, corridor=prior), False, value_weight, empty, demand)
        paths, features = result["paths"], result["features"]
        measured = v3.road_features(o, paths, v3.boundary_corners(paths, o["rig_bodies"]), clearance=self.cruise)
        if self.cruise:
            measured, cost = measured
        edge = measured[0]
        features[..., 5] = edge
        if not hybrid and demand is None:
            return result

        scores = result["scores"]
        if hybrid:
            # Reapply the four physical caps before selecting the command.
            heads = result["heads"]
            clear = (~v3.slow_contact(o, paths, demand)).float()
            drivable = torch.where(edge > .05, (-3*edge).exp(), 1.)*(features[..., 15] <= 0)
            signal = ((features[..., 6] == 0) & (features[..., 7] == 0)).float()
            caps = torch.stack((clear, drivable, signal, (-.2*features[..., 8]).exp()), -1)
            safety = torch.minimum(heads[..., :4], caps)
            if demand is not None:
                # Relax only the horizon veto when every proposal failed.
                # Keep the learned drivable head and all other physical caps.
                horizon = (demand.short_horizon & (features[..., 15] > 0) & (edge <= .05)
                           & (clear > 0) & (signal > 0) & (safety[..., 3] > 0))
                fallback = horizon & ~(safety > 0).all(-1).any(1, keepdim=True)
                gentle = fallback[:, -1:] & (heads[:, -1:, :4] > 0).all(-1)
                safety[:, -1, 1] = torch.where(gentle[:, 0], heads[:, -1, 1], safety[:, -1, 1])
                safety[:, 0, 1] = torch.where((fallback[:, :1] & ~gentle)[:, 0], heads[:, 0, 1], safety[:, 0, 1])
            weight = self.scorer.value_weight if value_weight is None else value_weight
            quality = v3.total_score(torch.ones_like(safety), heads[..., 4:8], heads[..., 8], weight)
            a, b, c, d = safety.unbind(-1)
            scores = (a*b*c*d)*quality
            result["heads"] = torch.cat((safety, heads[..., 4:]), -1)
        if demand is not None:
            scores = demand.prefer(o, scores, paths, result["controls"], features, cost)
        choice = scores.argmax(1)
        if demand is not None:
            selected = take(result.pop("applied"), choice)
        else:
            u = take(result["controls"], choice)
            angle = v3.rollout(o, u[:, None], False)[1][:, 0]
            selected = torch.stack((angle/P.WHEEL_PER_APPLIED, u[..., 1]), -1)
        result.update(scores=scores, choice=choice, traj=take(paths, choice), selected_controls=selected)
        return result


class V3Driver:
    """입력 행 순서와 독립적인 고정 배치. 요청 이력과 레버는 풀에서 읽고 제출한 뒤에만 갱신한다."""

    def __init__(self, checkpoint, hybrid=False, audit=False, expert=None, value_weight=None, *, batch_size=1, commands=True, graph_rows=None, cruise=True):
        size = batch_size
        self.expert = expert
        self.decoder = teacher.CoupledDecoder() if audit or expert else None
        self.record = None
        self.reset_episode(0)
        self.audit = audit
        self.hybrid = hybrid
        self.value_weight = value_weight
        self.size = size
        self.include_commands = bool(commands or self.decoder)
        self.checkpoint_id = None
        if isinstance(checkpoint, torch.nn.Module):
            self.net = checkpoint
        else:
            path = Path(checkpoint).resolve()
            with path.open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").hexdigest()[:12]
            self.checkpoint_id = dict(path=str(path), sha256=digest)
            state = torch.load(checkpoint, map_location="cpu", weights_only=True)
            if state.get("architecture") == "v4":
                from .v4 import V4
                self.net = V4.from_checkpoint(state)
            else:
                self.net = FrozenV3()
                # Pre-stage-5 files have no learned terminal head. Their
                # reference scores use the unfused tracker's FP32 rounding.
                self.net.proposal.legacy_tracker = "scorer.value_head.0.weight" not in state["model"]
                cruise = cruise and not self.net.proposal.legacy_tracker
                load_stage12_r0(self.net, state)
        self.architecture = getattr(self.net, "architecture", "v3")
        self.net.half().cuda().eval()
        self.graph = None
        from .v4 import RoadIntentProposal
        self.cruise = cruise and (isinstance(self.net, FrozenV3) or isinstance(self.net.proposal, RoadIntentProposal))
        if isinstance(self.net, FrozenV3):
            self.net.cruise = self.cruise
        self.width = DRIVING_WIDTH if self.cruise else WIDTH
        self.host = torch.empty((self.width+10)*size, dtype=torch.float32, pin_memory=True)
        self.input = torch.empty_like(self.host, device="cuda")
        end = self.width*size
        self.rows = self.host[:end].view(size, self.width).numpy()
        self.state = self.host[end:].view(torch.float64).view(size, 5).numpy()
        self.obs = views(self.input[:end].view(size, self.width))
        self.context = self.input[end:].view(torch.float64).view(size, 5)
        # Keep one graph for the whole pool. Large V4 batches reuse its scratch
        # space over consecutive tiles, including the diagnostic tensors.
        self.graph_rows = graph_rows or (8 if self.architecture == "v4" and size >= 16 else size)
        if self.graph_rows <= 0 or size % self.graph_rows:
            raise ValueError("그래프 행 수는 배치 크기의 약수여야 합니다.")
        self.tile = None
        self.graph_input = self.input if size == self.graph_rows else self.input.new_empty((self.width+10)*self.graph_rows)
        self.events = [torch.cuda.Event(enable_timing=True) for _ in range(4)]
        self.capture_s = 0.

    def _forward(self):
        n = self.graph_rows
        rows = self.graph_input[:n*self.width].view(n, self.width)
        obs = views(rows)
        if self.cruise:
            obs["cruise"] = rows[:, WIDTH:]
        context = self.graph_input[n*self.width:].view(torch.float64).view(n, 5)
        self.result = self.net(obs, hybrid=self.hybrid, value_weight=self.value_weight, empty=False)
        return _output(self.result, obs, context, self.include_commands)

    @torch.inference_mode()
    def _capture(self):
        start = time.perf_counter()
        self.input.copy_(self.host, non_blocking=True)
        if self.graph_rows < self.size:
            self._load_tile(0)
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(3):
                self._forward()
        stream.synchronize()
        if self.architecture == "v4" and self.size > 1:
            # Release the eager warm-up buffers before the private graph pool is allocated.
            del self.result
            torch.cuda.empty_cache()
        self.graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(self.graph, stream=stream):
            self.out = self._forward()
        if self.graph_rows < self.size:
            self.tile = self.result, self.out
            self.result = {k: t.new_empty((self.size, *t.shape[1:])) for k, t in self.result.items()}
            self.out = self.out.new_empty(self.out.numel() * (self.size//self.graph_rows))
        self.response = torch.empty_like(self.out, device="cpu", pin_memory=True)
        self.arrays = {}
        start_col = 0
        for key, shape in _OUTPUTS.items():
            if key == "commands" and not self.include_commands:
                continue
            end = start_col + self.size*math.prod(shape)
            self.arrays[key] = self.response[start_col:end].view(self.size, *shape).numpy()
            start_col = end
        self.capture_s = time.perf_counter()-start

    def _load_tile(self, start):
        n = self.graph_rows
        obs = self.input[:self.size*self.width].view(self.size, self.width)
        self.graph_input[:n*self.width].view(n, self.width).copy_(obs[start:start+n])
        self.graph_input[n*self.width:].view(torch.float64).view(n, 5).copy_(self.context[start:start+n])

    def _replay_tiles(self):
        result, packed = self.tile
        n = self.graph_rows
        for i in range(0, self.size, n):
            self._load_tile(i)
            self.graph.replay()
            for key, tensor in result.items():
                self.result[key][i:i+n].copy_(tensor)
            offset = 0
            for array in self.arrays.values():
                width = array[0:1].size
                begin = offset*self.size + i*width
                self.out[begin:begin+n*width].copy_(packed[n*offset:n*(offset+width)])
                offset += width

    def fixed_signals(self, paths, start=0):
        """Re-evaluate a fixed plan on the current lane after each branch step."""
        rows = slice(start, start+len(paths))
        speed, _, previous, intent = torch.from_numpy(self.state[rows, :4]).float().unbind(1)
        obs = {k: torch.from_numpy(x) for k, x in views(self.rows[rows]).items()}
        if self.cruise:
            obs["cruise"] = torch.from_numpy(self.rows[rows, WIDTH:])
        zero = torch.zeros(len(paths), dtype=torch.bool)
        lever, request = lane_signals(torch.from_numpy(paths), obs["corridor"], previous, intent, zero, speed, sustain=self.cruise,
                                      required=required_lanes(obs)[:, 0] if self.cruise else None)
        return lever.int().numpy(), request.int().numpy()

    def request(self, pool, slots=None):
        return pool.step_until_policy(slots=slots, prepare=self.capture if self.graph is None else None)

    def enqueue_pool(self, pool):
        """Pack exactly the pending rows. Call collect before reusing this driver."""
        start = time.perf_counter()
        self.pack(pool)
        elapsed = time.perf_counter() - start
        self.enqueue(pool.count)
        return elapsed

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
        if self.tile is None:
            self.graph.replay()
        else:
            self._replay_tiles()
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
        actions = Actions(**result)
        # 진단과 교사 채점도 실제로 실행된 정지 명령을 마지막 후보에서 읽는다.
        if actions.commands is not None:
            actions.commands[actions.all_zero.astype(bool), -1] = 0., -4.
        return actions

    def replay(self, count):
        self.enqueue(count)
        return self.collect()

    def timings_ms(self):
        a, b, c, d = self.events
        return a.elapsed_time(b), b.elapsed_time(c), c.elapsed_time(d)

    def reset_episode(self, seed):
        self.history = History()
        self.previous = None
        self.last = {}
        self.intent = 0
        self.rng = np.random.default_rng(seed)
        if self.expert:
            self.expert.reset_episode(seed)

    def warm(self):
        start = time.perf_counter()
        if self.expert:
            self.expert.warm()
        self.capture()
        return time.perf_counter()-start

    def select_mode(self, hybrid):
        """워크벤치에서 collect를 마친 뒤에만 전환한다. 가중치와 입력은 그대로 공유한다."""
        if hybrid == self.hybrid:
            return
        # 채점 방식은 그래프 캡처 때 고정된다. 각 그래프에 연결된 결과와
        # CPU 응답을 함께 교체해야 다른 분기의 미제출 명령이 덮어쓰이지 않는다.
        if self.graph is not None:
            current = self.graph, self.result, self.out, self.response, self.arrays, self.tile
            other = getattr(self, '_other_mode', None)
            self._other_mode = current
            if other is None:
                self.graph = None
            else:
                self.graph, self.result, self.out, self.response, self.arrays, self.tile = other
        self.hybrid = hybrid

    def capture(self):
        if self.graph is None:
            self.infer(observe(P.warm_scenes()[0])[0])

    def infer(self, obs):
        """준비된 관측을 사용하는 오프라인 평가도 같은 입력 행과 결과 버퍼를 거친다."""
        for key, dst in views(self.rows[0]).items():
            if key == "corridor_meta" and obs[key].shape == (5,):
                dst[:5], dst[5:] = obs[key], (0., -1.)
            else:
                np.copyto(dst, obs[key])
        ego = obs["ego_hist"][-1]
        if self.cruise:
            archived = {k: torch.from_numpy(x[None]) for k, x in views(self.rows[0]).items()}
            self.rows[0, WIDTH:] = np.concatenate([np.ravel(x) for x in driving(archived)])
        self.state[0] = ego[3], ego[6], 0, 0, 1
        a = self.replay(1)
        return int(a.choice[0]), a.scores[0].copy(), a.traj[0].copy(), a.controls[0].copy(), a.commands[0].copy() if a.commands is not None else None

    @torch.inference_mode()
    def diagnostics(self, obs):
        self.infer(obs)
        return {k: v[:1].clone() for k, v in self.result.items()}

    def replay_record(self):
        """Serialize the single live input after sending the response, including signal history."""
        # The response has already been sent and collect() synchronized the last event.
        upload, kernel, download = self.timings_ms()
        return dict(cuda_ms=kernel, upload_ms=upload, download_ms=download,
                    wall_infer_ms=self.last["infer_ms"],
                    vram_alloc_mb=torch.cuda.memory_allocated()/2**20,
                    vram_reserved_mb=torch.cuda.memory_reserved()/2**20,
                    checkpoint_id=self.checkpoint_id, value_weight=self.value_weight, cruise=self.cruise,
                    corridor_meta=views(self.rows[0])["corridor_meta"].tolist(),
                    zero_mask=self.last["choice_terms"]["zero_mask"],
                    packed=base64.b64encode(self.host.numpy()).decode("ascii"))

    def restore_record(self, record):
        data = np.frombuffer(base64.b64decode(record["packed"], validate=True), dtype=np.float32)
        if data.shape != self.host.numpy().shape:
            raise ValueError("V3 observation layout mismatch")
        self.host.numpy()[:] = data
        if not np.array_equal(views(self.rows[0])["corridor_meta"], record["corridor_meta"]):
            raise ValueError("V3 corridor mismatch")
        return self.replay(1)

    def solve(self, scene, preview=None):
        start = time.perf_counter()
        dt = scene["t"]-self.history.t if self.history.t is not None else math.inf
        if not 0 < dt <= 2.:
            self.previous = None
        _, keys = observe(scene, self.history, buffer=self.rows[0])
        fresh = 0 < dt <= .3
        self.state[0] = (scene["ego"]["v"], scene["ego"].get("steer", 0.),
                         self.last.get("lever", 0) if fresh else 0, self.intent if fresh else 0, 1)
        observed = time.perf_counter()
        actions = self.replay(1)
        inferred = time.perf_counter()
        answer = actions.answer(scene, 0)
        self.heads = actions.heads[0]
        self.commands = actions.commands[0] if actions.commands is not None else None
        self.intent = int(actions.intent[0])
        self.last = actions.metrics(keys, 0, self.hybrid, (observed-start)*1000, (inferred-observed)*1000, self.architecture)
        self.history.remember(scene, answer["traj"], answer["controls"]["accel"])
        self.last["inference_ms"] = (time.perf_counter()-start)*1000
        if preview is not None and preview.due(scene):
            preview.offer_scored(scene, self.result["paths"][0], self.result["scores"][0], torch.from_numpy(actions.traj[0]))
        if self.decoder:
            choice, traj, commands = int(actions.choice[0]), actions.traj[0], actions.commands[0]
            w = teacher.observe(self.decoder, scene)
            if self.expert:
                expert = self.expert.solve(scene)
                pool = teacher.lattice(self.decoder, scene, w, expert, self.rng)
                commands = np.concatenate((pool, commands))
            labels = teacher.evaluate(self.decoder, scene, w, commands, self.previous)
            if self.expert:
                best = int(labels.score.argmax())
                if labels.score[best] == 0.:
                    best = int(labels.paths[..., 3].sum(1).argmin())
                self.record(scene, w, commands, labels, best, answer, student_count=K)
            self.last.update(audit_metrics(w, labels, traj, choice))
            self.previous = scene["t"], road.to_world(scene["pose"], traj[:, :2])
            if self.audit:
                self.last["measured_edge_m"] = measured_edge(scene, w)
        return answer
