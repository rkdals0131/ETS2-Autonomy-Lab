"""워크벤치 작업 객체 안에서만 실행하는 CityVec 정책 요청 워커."""

from base64 import b64encode
from copy import deepcopy
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
from vec_eval import CB, CityVec, PolicyDriver, groups, torch
from catalog.development import read_plan
from traj.observation import views
from traj import motion_model
from sim_world import road as coords

sys.path.insert(0, str(CB.ROOT / 'apps/sim'))
from viewer.replay import append


def points(xy):
    # Qt가 좌표마다 Python 객체를 만들지 않고 한 번에 읽는 float32 쌍이다.
    return b64encode(np.asarray(xy, dtype='<f4').round(2).tobytes()).decode('ascii')


def frame(pool, driver, actions, i, k=None):
    slot = pool.rows[i].slot
    state = pool.state(slot)
    obs = views(driver.rows[i])
    info = pool.details[i]
    choice = int(actions.choice[i]) if k is None else k
    result = driver.result
    paths = result['paths'][i, :, :, :2].float().cpu().numpy()
    boxes = [
        [1, x, y, math.atan2(s, c), 2 * half_length, 2 * w, '']
        for x, y, c, s, half_length, w, *_, valid in obs['rig_bodies']
        if valid
    ]
    for j in range(info.count):
        x, y, c, s = obs['agents'][j, -1, :4]
        boxes.append([0, x, y, math.atan2(s, c), *obs['agent_attr'][j, :2], str(info.ids[j])])
    relevant, futures = [], []
    if choice >= 0:
        xy = result['future'][i, choice, ..., :2].float().cpu().numpy()
        prob = result['logits'][i, choice].float().softmax(-1).cpu().numpy()
    for j, index in enumerate(actions.ids[i]):
        if index >= 0:
            relevant.append(str(info.ids[index]))
            if choice >= 0:
                for p, path in zip(prob[j], xy[j]):
                    futures.append([round(float(p), 4), points(path)])
    road = obs['corridor'][:165]
    normal = np.stack((-road[:, 3], road[:, 2]), 1)
    center = road[:, :2]
    lines = [center, *(center + normal * road[:, j : j + 1] for j in (6, 7))]
    lights = [
        [float(r[0]), float(r[1]), (-1, 0, 1, 2, 4, 8, 32)[r[3:10].argmax()]]
        for r, kind in zip(obs['signals'], obs['signal_type'])
        if kind == 1
    ]
    stop = float(obs['corridor_meta'][4])
    return dict(
        **state,
        **pool.dashboard(slot),
        cmd_steer=float(actions.controls[i, 0, 0]),
        cmd_accel=float(actions.controls[i, 0, 1]),
        wheel_rad=float(pool.rows[i].steer),
        boxes=[[float(x) if isinstance(x, np.floating) else x for x in b] for b in boxes],
        lines=list(map(points, lines)),
        lights=lights,
        stop=stop if stop < 9999 else -1,
        edge=info.measured_edge,
        lever=int(actions.lever[i]),
        choice=choice,
        zero=bool(actions.all_zero[i]),
        scores=actions.scores[i].tolist(),
        masks=actions.zero_mask[i].tolist(),
        heads=actions.heads[i].tolist(),
        paths=list(map(points, paths)),
        relevant=relevant,
        futures=futures,
        selected=points(actions.traj[i, :, :2]),
        policy='신경망과 안전 제한' if driver.safety_limits else '신경망 단독',
    )


@torch.inference_mode()
def candidate(driver, k, i):
    # 제안기가 출력한 조향 변화율은 기존 TrajectoryModel 전개 함수로 절대 조향 명령으로 바꾼다.
    result = driver.result
    controls = result['controls'][:, k : k + 1]
    _, wheel = motion_model.rollout(driver.obs, controls)
    traj = result['paths'][:, k, :, :4]
    return (
        traj[i].float().cpu().numpy(),
        torch.stack((wheel[i, 0] / motion_model.P.WHEEL_PER_APPLIED, controls[i, 0, :, 1]), -1).float().cpu().numpy(),
    )


class Session:
    def __init__(self):
        self.pool = self.file = None
        self.driver = None
        self.pending = []

    def close(self):
        if self.pool:
            self.pool.close()
        if self.file:
            self.file.close()
            self.file = None

    def start(self, plan, width):
        self.close()
        runs = read_plan(plan)['runs']
        grouped = groups(SimpleNamespace(model=None, mode=None), runs)
        if len(grouped) != 1:
            raise ValueError("동시에 보는 장면의 모델과 채점 방식을 맞춰 주세요.")
        ((model, safety_limits, weight),) = grouped
        key = model, weight, width
        if getattr(self, 'key', None) != key:
            self.driver = None
        self.key = key
        self.root = plan.parent
        CB.check_run_names(runs)
        self.pool = CityVec(width + 2)
        self.width = width
        self.source = self.suspended = None
        self.original = list(range(len(runs)))
        self.names = {}
        self.info = {}
        self.modes = {safety_limits: self.original}
        for i, r in enumerate(runs):
            self.names[i] = r['name']
            args = r['args']
            self.info[i] = dict(
                city=r.get('strip', ''),
                duration=float(args[args.index('--seconds') + 1]) if '--seconds' in args else None,
            )
            self.pool.configure(i, [*args, '--out', str(self.root / r['name'])], safety_limits=safety_limits)
        self.pending = []
        self.forced = self.copy_ms = None
        self.begin('drive')

    def begin(self, name):
        if self.file:
            self.file.close()
        self.file = (self.root / (name + '.b3')).open('xb')
        self.previous = {}
        self.latest = {}

    def branch(self, source, kind, k):
        a, b = self.width, self.width + 1
        mode = next(iter(self.modes))
        pair = [False, True] if kind == 'modes' else [mode, mode]
        start = time.perf_counter_ns()
        for j, safety_limits in zip((a, b), pair):
            self.pool.snapshot_copy(source, j, safety_limits=safety_limits)
        self.copy_ms = (time.perf_counter_ns() - start) / 1e6
        self.names[a], self.names[b] = 'A · ' + self.names[source], 'B · ' + self.names[source]
        # 다음 재생에서 GPU 출력 버퍼를 재사용한다. 아직 제출하지 않은 명령만 보관한다.
        self.suspended = self.modes, self.previous, self.latest, deepcopy(self.pending)
        self.source = source
        self.modes = {False: [a], True: [b]} if kind == 'modes' else {mode: [a, b]}
        self.forced = k if kind == 'candidate' else None
        self.pending = []
        self.begin('branch-' + str(time.time_ns()))

    def resume(self):
        self.file.close()
        self.file = (self.root / 'drive.b3').open('ab')
        self.modes, self.previous, self.latest, self.pending = self.suspended
        self.source = self.suspended = self.copy_ms = self.forced = None

    def advance(self):
        pool = self.pool
        for slots, actions in self.pending:
            pool.step_until_policy(slots=slots)
            actions.submit(pool)
        self.pending = []
        model, weight, width = self.key
        branch = self.source is not None
        for safety_limits, slots in self.modes.items():
            if self.driver is None:
                self.driver = PolicyDriver(model, safety_limits=safety_limits, batch_size=width, value_weight=weight, commands=False)
            d = self.driver
            d.select_mode(safety_limits)
            active = d.request(pool, slots)
            for j in set(slots) - set(active):
                state = pool.state(j)
                self.latest[j] = dict(self.latest.get(j, {}), **state, name=self.names[j])
            # 분기 두 행은 원래 추론 배치 크기가 1이어도 독립적으로 실행한다.
            for start in range(0, len(active), width):
                ids = active[start : start + width]
                pool.step_until_policy(slots=ids)
                d.enqueue_pool(pool)
                actions = d.collect()
                for i, j in enumerate(ids):
                    k, step = None, 0
                    if j == width + 1 and self.forced is not None:
                        k = self.forced
                        if j not in self.latest:
                            self.script = candidate(d, k, i)
                            self.t0 = pool.rows[i].t
                            pose = pool.state(j)
                            self.origin = pose['x'], pose['y'], pose['yaw']
                        step = round((pool.rows[i].t - self.t0) * 10)
                        if step < 10:
                            path, cmd = self.script
                            actions.controls[i] = cmd[np.minimum(np.arange(80) + step, 79)]
                            pose = pool.state(j)
                            current = pose['x'], pose['y'], pose['yaw']
                            shifted = path[np.minimum(np.arange(80) + step, 79)]
                            shifted[:, :2] = coords.to_ego(current, coords.to_world(self.origin, shifted[:, :2]))
                            shifted[:, 2] += self.origin[2] - current[2]
                            actions.traj[i] = shifted
                            actions.all_zero[i] = 0
                            lever, intent = d.fixed_signals(shifted[None], i)
                            actions.lever[i], actions.intent[i] = lever[0], intent[0]
                        else:
                            k = self.forced = None
                    f = frame(pool, d, actions, i, k if k is not None and step == 0 else None)
                    if k is not None:
                        f['policy'] += f' · {k}번 고정 {step + 1}/10'
                    f['name'] = self.names[j]
                    f.update(self.info[self.source if branch else j])
                    self.latest[j] = f
                if len(active) > width:
                    actions = deepcopy(actions)
                self.pending.append((ids, actions))
        slots = [width, width + 1] if branch else self.original
        rows = [self.latest[j] for j in slots]
        return dict(
            path=str(self.file.name),
            index=append(self.file, rows, self.previous),
            done=not self.pending,
            copy_ms=getattr(self, 'copy_ms', None),
        )


def main():
    torch.set_num_threads(1)
    session = Session()
    try:
        for line in sys.stdin:
            cmd = json.loads(line)
            if 'plan' in cmd:
                session.start(Path(cmd['plan']), cmd['width'])
            elif 'resume' in cmd:
                session.resume()
                print(json.dumps(dict(resumed=True)), flush=True)
                continue
            elif 'source' in cmd:
                session.branch(**cmd)
            print(json.dumps(session.advance()), flush=True)
    finally:
        session.close()


if __name__ == '__main__':
    main()
