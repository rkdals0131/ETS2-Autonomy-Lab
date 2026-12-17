"""CUDA-only traffic driver. Teacher labels are computed after the student commits to a plan."""
from collections import deque
import time

import numpy as np
import torch

from mppi import planner as P, road
from . import road_teacher, scorer, v3_teacher as teacher
from .integrated import tracking_answer
from .v3 import K, RIG, V3, load_stage12_r0
from .v3_road_data import decision_metrics
from .v3_obs import SHAPES, observe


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


def lane_lever(traj, corridor, previous=0):
    """Signal the first sustained entry into an adjacent lane in the next five seconds."""
    xy = traj[:50, :2]
    delta = xy[:, None] - corridor[None, :, :2]
    at = corridor[np.einsum("ijk,ijk->ij", delta, delta).argmin(1)]
    dx, dy = (xy - at[:, :2]).T
    offset = dy * at[:, 2] - dx * at[:, 3]  # positive left, opposite the lever
    width = at[:, 5]
    # After drive_speed switches the reference lane the truck is still in the old lane.
    if abs(offset[0]) >= width[0] / 2:
        # Keep an existing request across the boundary until the new lane
        # becomes the reference or the truck reaches its centre region.
        target = at[0, 8 if previous < 0 else 9]
        if previous*offset[0] < 0 and previous*target < 0 and abs(offset[0]) < abs(target)-width[0]/4:
            return previous
        return 0
    target = np.where(offset > 0, at[:, 8], at[:, 9])
    inside = (abs(offset) > width / 2) & (abs(offset - target) < width / 4)
    side = np.where(inside, -np.sign(offset), 0)
    # Require half a second near the same lane centre.
    hits = np.flatnonzero(abs(np.convolve(side, np.ones(5), "valid")) == 5)
    return int(side[hits[0]]) if hits.size else 0


def audit_metrics(w, labels, traj, choice):
    """배포와 배치 진단 모두에서 선택이 끝난 후보를 같은 교사 기준으로 집계한다."""
    safe = labels.safety[-K:]
    metrics = decision_metrics(safe, labels.score[-K:], choice)
    _, offset, *_ = road_teacher.project(w.pf, traj[:, :2])
    return dict(**metrics, legal=metrics["strict_legal"], available=int((safe >= 1.).all(-1).sum()), safety=safe[choice].tolist(),
                teacher_scores=labels.score[-K:].tolist(), lateral_8s=float(offset[-1]),
                observed_m=float(w.end), goal_m=None if not np.isfinite(w.goal) else float(w.goal))


class V3Driver:
    def __init__(self, checkpoint, hybrid=False, audit=False, expert=None, value_weight=None):
        self.net = V3()
        load_stage12_r0(self.net, torch.load(checkpoint, map_location="cpu", weights_only=True))
        self.net.half().cuda().eval()
        self.hybrid = hybrid
        self.value_weight = value_weight
        self.audit = audit
        self.expert = expert
        self.decoder = teacher.CoupledDecoder() if audit or expert else None
        self.record = None
        self.reset_episode(0)

    def reset_episode(self, seed):
        self.history = deque(maxlen=21)
        self.plan = self.previous = None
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

    @torch.inference_mode()
    def capture(self):
        example, _ = observe(P.warm_scenes()[0])
        self.host = torch.empty(sum(v.size for v in example.values()), pin_memory=True)
        self.inputs = torch.empty_like(self.host, device="cuda")
        self.views, tensors = {}, {}
        i = 0
        for key, shape in SHAPES.items():
            j = i+example[key].size
            self.views[key] = self.host[i:j].view(*shape).numpy()
            tensors[key] = self.inputs[i:j].view(1, *shape)
            i = j
        self.copy(example)
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(3):
                self.net(tensors, hybrid=self.hybrid, value_weight=self.value_weight, empty=False)
        stream.synchronize()
        self.graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(self.graph, stream=stream):
            result = self.net(tensors, hybrid=self.hybrid, value_weight=self.value_weight, empty=False)
            self.result = result
            self.out = torch.cat((result["choice"].float(), result["scores"].flatten(),
                                  result["traj"][..., :4].flatten(), result["selected_controls"].flatten(),
                                  result["controls"].flatten(), result["heads"].flatten(),
                                  result["ids"].masked_fill(~result["active"], -1).float().flatten()))
        self.graph.replay()
        torch.cuda.synchronize()

    def copy(self, obs):
        for k, view in self.views.items():
            np.copyto(view, obs[k])
        self.inputs.copy_(self.host, non_blocking=True)

    @torch.inference_mode()
    def infer(self, obs):
        self.copy(obs)
        self.graph.replay()
        values = self.out.cpu().numpy()
        if not np.isfinite(values).all():
            raise ArithmeticError("Nonfinite GPU prediction")
        end = K+481+K*160
        choice, scores, traj, applied, controls, heads, ids = np.split(
            values, [1, K+1, K+321, K+481, end, end+9*K])
        self.heads = heads.reshape(K, 9)
        # 후보 순서대로 접촉, 도로, 신호, 속도 제한에 각각 1, 2, 4, 8을 배정한다.
        self.zero_mask = np.packbits(self.heads[:, :4] == 0, axis=1, bitorder="little").ravel().tolist()
        self.indices = ids.tolist()
        return int(choice[0]), scores, traj.reshape(80, 4), applied.reshape(80, 2), controls.reshape(K, 80, 2)

    @torch.inference_mode()
    def diagnostics(self, obs):
        self.copy(obs)
        self.graph.replay()
        return {k: v.clone() for k, v in self.result.items()}

    @torch.inference_mode()
    def solve(self, scene, preview=None):
        start = time.perf_counter()
        # The oldest observation is two seconds back. A paused or restarted clock
        # must not carry a plan or a comparison path across episodes.
        if self.history and not 0 < scene["t"] - self.history[-1]["t"] <= 2.:
            self.history.clear()
            self.plan = self.previous = None
            self.last = {}
            self.intent = 0
        obs, keys = observe(scene, self.history, self.plan)
        observed = time.perf_counter()
        choice, scores, traj, applied, commands = self.infer(obs)
        inferred = time.perf_counter()
        all_zero = not scores.any()
        if all_zero:
            # No admissible proposal. Hold measured steering and brake, including
            # at standstill. The tracking path is a constant-curvature stop.
            choice = -1
            speed = max(0., float(scene["ego"]["v"]))
            wheel = float(scene["ego"].get("steer", 0.))
            brake = 4.
            t = np.minimum(np.arange(1, 81)*.1, speed/brake)
            distance = t*(speed-.5*brake*t)
            yaw = distance*np.tan(wheel)/RIG.wheelbase_m
            arc = distance*np.sinc(yaw/(2*np.pi))
            traj = np.stack((arc*np.cos(yaw/2), arc*np.sin(yaw/2), yaw, np.maximum(0., speed-brake*t)), -1)
            applied[:] = wheel/P.WHEEL_PER_APPLIED, -brake
            if self.decoder:
                # Audit the executed stop in the last slot, never proposal zero.
                commands[-1] = 0., -brake
        answer = tracking_answer(scene, traj)
        # Reject single-cycle requests and dropouts. Never carry an indication
        # across an invalid plan, a direction reversal or a long answer gap.
        previous = self.last.get("lever", 0)
        if self.history and scene["t"]-self.history[-1]["t"] > .3:
            previous = self.intent = 0
        intent = 0 if all_zero else lane_lever(traj, obs["corridor"], previous)
        lever = intent if intent == self.intent else previous
        answer["lever"] = 0 if all_zero or previous*intent < 0 else lever
        self.intent = intent
        steer = applied[:, 0]
        answer["controls"] = dict(dt=.1, steer=np.append(steer, steer[-1]).tolist(), accel=applied[:, 1].tolist())
        terms = [] if all_zero else self.heads[choice].tolist()
        self.last = dict(observe_ms=(observed-start)*1000, infer_ms=(inferred-observed)*1000,
                         relevant_ids=[keys[int(i)] for i in self.indices if i >= 0],
                         choice_terms=dict(safety=terms[:4], quality=terms[4:], all_zero=all_zero, zero_mask=self.zero_mask),
                         branch="v3-hybrid" if self.hybrid else "v3-raw", choice=choice, scores=scores.tolist(),
                         lever=answer["lever"], inference_ms=(time.perf_counter()-start)*1000)
        if self.decoder:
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
        self.history.append(scene)
        self.plan = scene, answer["traj"]
        return answer
