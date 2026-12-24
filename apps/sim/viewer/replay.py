"""프레임 본문과 시간·이벤트 색인을 분리해 재생에 필요한 시점만 읽는다."""

import gzip
import json
import math
from pathlib import Path
import sys
import zlib

sys.path.append(str(Path(__file__).resolve().parents[3]/"tools"))
import recorded_names  # noqa: E402

EVENTS = ('충돌', '적색 위반', '긴급 제동', '경계 5cm', '전부 탈락', '차로 요청', '저크', '차량 응답 차이')
COLORS = ('#ce164c', '#f54524', '#d97100', '#9b46c5', '#253453', '#00887e', '#306cdb', '#934223')


def annotate(frame, previous):
    dt = frame['t'] - previous.get('t', frame['t'])
    if dt > 0 and not frame.get('legacy'):
        frame['jerk'] = (frame['a'] - previous['a']) / dt
    flags = [frame.get(k, 0) > previous.get(k, 0) for k in ('collisions', 'red', 'emergencies')]
    flags.extend(
        (
            frame.get('edge', 0) > 0.05,
            frame.get('zero') or frame.get('choice') == -1,
            frame.get('lever'),
            abs(frame.get('jerk', 0)) > 2.5,
            bool(frame.get('plant_error')),
        )
    )
    frame['flags'] = flags
    old = previous.get('flags', [False] * len(flags))
    return [i for i, flag in enumerate(flags) if flag and (i < 3 or flag != old[i])]


def append(file, frames, previous):
    marks = [annotate(f, previous.get(i, {})) if f else [] for i, f in enumerate(frames)]
    previous.update((i, f) for i, f in enumerate(frames) if f)
    data = zlib.compress(json.dumps(frames, separators=(',', ':'), allow_nan=False).encode(), 1)
    header = [len(data), marks, max(f['t'] for f in frames if f)]
    file.write(json.dumps(header).encode() + b'\n')
    offset = file.tell()
    file.write(data)
    file.flush()
    return [offset, *header]


class Recording:
    def __init__(self, path, live=False):
        self.path = Path(path)
        self.index = []
        self.frames = []
        if self.path.suffix == '.b3':
            if not live:
                with self.path.open('rb') as file:
                    end = self.path.stat().st_size
                    while line := file.readline():
                        if not line.endswith(b'\n'):
                            break
                        size, marks, t = json.loads(line)
                        if size <= 0 or file.tell() + size > end:
                            break
                        self.index.append([file.tell(), size, marks, t])
                        file.seek(size, 1)
        else:
            self.legacy(self.path.parent)
        if not live and not self.index:
            raise ValueError('표시할 수 있는 주행 프레임이 없습니다.')

    def read(self, i):
        if self.frames:
            return [self.frames[i]]
        pos, size = self.index[i][:2]
        with self.path.open('rb') as f:
            f.seek(pos)
            return json.loads(zlib.decompress(f.read(size)))

    def legacy(self, root):
        def rows(name):
            path = recorded_names.result(root, name + '.jsonl')
            if not path.exists():
                path = recorded_names.result(root, name + '.jsonl.gz')
            if path.exists():
                with (gzip.open if path.suffix == '.gz' else open)(path, 'rt', encoding='utf8') as f:
                    yield from map(json.loads, f)

        metrics = root / 'metrics.json'
        result = json.loads(metrics.read_text(encoding='utf8')) if metrics.exists() else {}
        episodes = list(rows('episode'))
        if not episodes:
            raise ValueError('저장된 주행 프레임이 없습니다.')
        choices = list(rows('neural'))
        times = [r['t'] for r in episodes]
        # 정책 로그에 시각이 없는 구형 기록은 실행 설정의 호출 주기를 사용한다.
        period = result.get('execution', {}).get('sample_every_s', 0.1)
        reds = [r['t'] for r in rows('decisions') if r.get('event') == 'red light crossed']
        prev = {}
        previous_sample = None
        distance = emergencies = current = 0
        for i, t in enumerate(times):
            row = episodes[i]
            x, y, yaw, v, a, hitch = row['ego']
            c, s = math.cos(yaw), math.sin(yaw)

            def local(px, py):
                return [(px - x) * c + (py - y) * s, (py - y) * c - (px - x) * s]

            if i:
                distance += math.dist((x, y), episodes[i - 1]['ego'][:2])
            if row.get('acc', [0])[0] == 6 and (not i or episodes[i - 1]['acc'][0] != 6):
                emergencies += 1
            power = row.get('powertrain')
            f = dict(
                name=root.name,
                t=t,
                v=v,
                a=a,
                distance=distance,
                emergencies=emergencies,
                red=sum(r <= t for r in reds),
                applied=(row.get('lat') or [None])[0],
                lever=row.get('lever', 0),
                history=[local(*r['ego'][:2]) for r in episodes[max(0, i - 75) : i + 1]],
                lights=[[*local(px, py), state] for px, py, state in row.get('lights', [])],
                boxes=[[0, *local(b[1], b[2]), b[3] - yaw, b[4], b[5], str(b[0])] for b in row.get('ai', [])],
                stop=row.get('stop', [0, -1])[1],
                legacy=True,
            )
            if previous_sample and t > previous_sample[0]:
                f['jerk'] = (a - previous_sample[1]) / (t - previous_sample[0])
            previous_sample = (t, a)
            if power and len(power) >= 4:
                f.update(gear=power[0], brake=power[3], throttle=power[2])
            if i == len(times) - 1:
                f.update(
                    end=result.get('end_reason'),
                    collisions=result.get('collisions', 0),
                    red=result.get('red_violations', f['red']),
                )
            sample = f
            # 5 Hz 차체 기록 사이에 들어오는 10 Hz 결정도 각각 보존한다.
            while current < len(choices) and (
                i + 1 == len(times) or choices[current].get('t', current * period) < times[i + 1] - 0.0001
            ):
                q = choices[current]
                when = q.get('t', current * period)
                f = dict(sample)
                f['t'] = max(when, t)
                terms = q.get('choice_terms') or {}
                f.update(
                    choice=q.get('choice'),
                    scores=q.get('scores', []),
                    masks=terms.get('zero_mask', []),
                    zero=terms.get('all_zero', False),
                    lever=q.get('lever', f['lever']),
                    relevant=q.get('relevant_ids', []),
                    policy=q.get('branch', ''),
                )
                if q.get('measured_edge_m') is not None:
                    f['edge'] = q['measured_edge_m']
                if 'choice' in q:
                    f['heads_selected'] = terms.get('safety', []) + terms.get('quality', [])
                current += 1
                self.index.append([0, 0, [annotate(f, prev)], f['t']])
                self.frames.append(f)
                prev = f
            if not self.index or self.index[-1][3] < t - 0.0001:
                self.index.append([0, 0, [annotate(f, prev)], t])
                self.frames.append(f)
                prev = f
