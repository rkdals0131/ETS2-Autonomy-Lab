"""Views of the yard and traffic records collected by catalog.py."""
from pathlib import Path
from math import cos, degrees, hypot, sin

from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QColor, QPen, QPolygonF

import catalog
from models import Row

PROJECT = 'ETS2'

GREEN, ORANGE = '#116956', '#bb501a'


def route_name(strip):
    city = strip.rsplit('-', 1)[-1]
    return {'hamburg':'함부르크', 'leipzig':'라이프치히', 'stuttgart':'슈투트가르트',
            'lyon':'리옹', 'reims':'랭스', 'dijon':'디종', 'calais':'칼레', 'munchen':'뮌헨',
            'kassel':'카셀', 'erfurt':'에르푸르트'}.get(city, '게임 경로 13' if strip == 'game-13' else strip)


def scenario_name(case):
    return {'stopped':'정지 차량 접근', 'open':'옆 차로가 비어 있음', 'blocked':'옆 차로에 차량이 있음',
                    'follow':'앞차 추종', 'stop':'정지한 앞차에 접근', 'natural0':'기본 교통 상황'}.get(case, case)


def controller(policy):
    return {'mppi':'MPPI 제어기', 'v3-teacher':'학습 데이터 생성용 제어기',
            'v3-raw':'신경망 단독', 'v3-hybrid':'신경망과 물리 규칙 병용'}.get(policy, policy)


def outcome(code):
    return {'off_goal':'목적지 도달 조건 미충족', 'unverified_arrival':'도착 위치 확인 불가',
            'collision':'충돌', 'arrived':'목적지 도착', 'lane_end':'차로 끝에서 정지', 'timeout':'제한 시간 초과',
            'standing':'장시간 정지', 'left_strip':'차로 위치 추적 실패'}.get(code, code)


def parking(item):
    r, scene, goal, result, trace, plan = item['_parking']
    spot = r['spot']
    label = ('부다페스트' if scene['city'].lower() == 'budapest' else scene['city'].title()) if scene else r['yard']
    error = hypot(float(r['err_lon_m']), float(r['err_lat_m']))
    status = {'1': '성공', '0': '실패'}.get(r['success'], '미확인')
    conditions = {'실행 경로': '--study park', '야드': r['yard'], '주차 위치': spot,
                  '난이도': r['difficulty'], '차량 설정': r['variant']}
    if scene:
        start = scene['start']
        conditions['트랙터 출발 위치'] = f"{start['x']:.3f}, {start['y']:.3f} m   /   {degrees(start['th']):.2f}°"
    if goal:
        conditions['트레일러 후단 목표 위치'] = f"{goal['x']:.3f}, {goal['y']:.3f} m   /   {degrees(goal['yaw']):.2f}°"
    name = f'{label} {spot}번 주차면'
    if result.parent != catalog.SIM_OUT/'yard-study':
        name += ' / '+result.parent.name+' / '+r['variant']
    run = Row(
        result.relative_to(catalog.ROOT).as_posix()+'/'+trace.stem, item, name, status,
        {'난이도': r['difficulty'], '위치 오차 (m)': f'{error:.3f}', '방향 오차 (°)': r['err_th_deg'],
         '최대 굴절각 (°)': r['max_beta_deg'], '시간 (s)': r['time_s']},
        properties={'야드': scene['company'].title() if scene else r['yard'],
         '추종기': 'Yard Follow', '차량 모델': 'RigModel'},
        conditions=conditions,
        measurements=[('주차 완료', status, ''),
         ('후단 위치 오차', f'≈ {error:.3f}', 'm'),
         ('후단 방향 오차', r['err_th_deg'], '°'),
         ('최대 굴절각', r['max_beta_deg'], '°'),
         ('주행 시간', r['time_s'], 's'),
         ('진행 방향 전환', r['cusps'], '회'), ('재계획', r['replans'], '회'),
         ('종방향 오차', r['err_lon_m'], 'm'), ('횡방향 오차', r['err_lat_m'], 'm')],
        note=r['why'], files=item['files'])
    if trace.is_file():
        run.plot = Yard(scene, goal, catalog.rows(trace), catalog.rows(plan) if plan.is_file() else [])
    return run


def traffic(item):
    study, runs, plan, summaries = item['_traffic']
    for recipe, metric, samples, directory in runs:
        args = recipe['args']
        conditions = {'경로 ID': recipe['strip'], '계획 시드': recipe.get('seed', '미기록')}
        for flag, label in [('--start-speed', '초기 속도 (km/h)'), ('--set-speed', '설정 속도 (km/h)'),
                            ('--seconds', '제한 시간 (s)'), ('--start', '시작 자세')]:
            if flag in args:
                conditions[label] = args[args.index(flag)+1]
        for i, inject in enumerate(a for j, a in enumerate(args) if j and args[j-1] == '--inject'):
            conditions[f'추가 차량 {i+1}'] = inject
        case = recipe.get('case', '')
        scenario = scenario_name(case)
        name = route_name(recipe['strip']) + ('  '+scenario if scenario else '')
        policy = recipe.get('policy', '규칙 기반 제어')
        if policy == 'v3':
            policy = 'v3-hybrid' if '--v3-hybrid' in recipe.get('mppi_args','').split() else 'v3-raw'
        if recipe.get('rig'):
            conditions['차량 편성'] = recipe['rig']
        if case:
            conditions['시나리오 ID'] = case
        conditions['제어 방식'] = controller(policy)
        conditions['실행 ID'] = recipe['name']
        conditions['실행 계획 파일'] = plan.parent.name+'/'+plan.name
        key = directory if directory else plan/recipe['name']
        row = Row(key.relative_to(catalog.ROOT).as_posix(), item, name, '계획만 있음',
                  question=study.get('purpose', ''), conditions=conditions,
                  files=item['files'].copy())
        if recipe.get('policy') == 'v3':
            row.observation = recipe
        row.columns = {'제어 방식':controller(policy), '시드':recipe.get('seed')}
        if recipe.get('model'):
            conditions['모델 파일'] = recipe['model']
            folder = Path(recipe['model']).parent.parent.name
            row.columns['모델'] = {'v3-stage3':'초기 버전', 'v3-stage3-v2':'두 번째 버전',
                                 'v3-stage3-v3':'세 번째 버전'}.get(folder, folder)
        if not metric:
            yield row
            continue
        row.files.update({'결과': directory/'metrics.json', '판단 기록': catalog.watch(directory/'decisions.jsonl'),
                          '상태': directory/'episode.jsonl.gz'})
        m = metric
        changes = m['lateral']['lane_changes']
        stops = m['stop_list']
        row.status = outcome(m['end_reason'])
        if study and m['end_reason'] == 'timeout':
            row.status = f"{m['sim_s']:g}초 관찰"
        row.columns.update({'ACC 비상 모드 진입': m['acc_emergencies'], '정차': len(stops),
                            '충돌': m['collisions'], '차로 변경': changes['done']})
        conditions['결과 폴더'] = directory.relative_to(catalog.ROOT).as_posix()
        row.properties = {'차량 모델': m['lateral']['model']}
        conditions['제어 설정'] = recipe.get('mppi_args', '')
        conditions['실제 시드'] = m['seed']
        if samples:
            conditions['처음 기록된 속도'] = f"{samples[0][1]:.1f} km/h   ({samples[0][0]} s)"
            row.plot = Speed(samples, stops)
        for i, car in enumerate(m['injections']):
            conditions[f'실제 차량 {i+1}'] = car['name']
        conditions['실행 명령'] = m['policy']['command']
        row.measurements = [('ACC 비상 모드 진입', m['acc_emergencies'], '회'), ('정차', len(stops), '회')]
        for i, stop in enumerate(stops, 1):
            row.measurements.extend([
                (f"정차 {i} 원인", stop['cause'], ''),
                (f"정차 {i} 시점", stop['t'], 's'),
                (f"정차 {i} 간격", stop['distance_m'], 'm'),
                (f"정차 {i} 지속 시간", stop['duration_s'], 's')])
        row.measurements.extend([
            ('충돌', m['collisions'], '건'), ('신호 위반', m.get('red_violations'), '건'), ('차로 변경 완료', changes['done'], '회'),
            ('최저 종가속도', f"{m['min_accel_mps2']:.2f}", 'm/s²'),
            ('이동 거리', f"{m['distance_m']:.1f}", 'm'),
            ('주행 시간', round(m['sim_s'], 2), 's')])
        record = summaries.get(directory.parent, {}).get(recipe['name'])
        if record:
            row.files['결과 집계'] = directory.parent/'summary.json'
            show_finish(row, record)
        if 'seed' in recipe and m['seed'] != recipe['seed']:
            row.note = f"계획 시드 {recipe['seed']} 실행 시드 {m['seed']}"
        yield row


def show_finish(row, record):
    row.status = outcome(record['end'])
    row.properties['시뮬레이터 종료 사유'] = outcome(record['sim_end'])
    row.conditions['시뮬레이터 종료 코드'] = record['sim_end']
    row.conditions['평가 결과 코드'] = record['end']
    route = record.get('route')
    if record['sim_end'] == 'arrived' and route and 'progress_pct' in route:
        row.properties['GPS 판정'] = row.status
        row.measurements += [('GPS 경로 진행률',route['progress_pct'],'%'),
                             ('앞범퍼에서 목적지까지 거리',route['front_goal_m'],'m')]


def experiments(item):
    if '_locked' in item:
        r, edge, policy, run = item['_locked']
        args = run['args']
        setup = {'주변 차량':'있음'}
        if '--no-traffic' in args:
            setup['주변 차량'] = '없음'
        for flag, label, unit in [('--set-speed','설정 속도','km/h'), ('--seconds','제한 시간','초')]:
            if flag in args:
                setup[label] = f'{args[args.index(flag)+1]} {unit}'
        segments = edge['segments'] if edge is not None else []
        count = len(segments) if edge is not None else None
        measurements = [('도로 이탈', count, '건')]
        for i, segment in enumerate(segments,1):
            measurements.extend([(f'구간 {i} 시작',segment['first'],'s'),
                                 (f'구간 {i} 끝',segment['last'],'s'),
                                 (f'구간 {i} 최대 이탈 거리',f"{segment['peak_m']:.3f}",'m')])
        measurements.extend([('충돌',r['collisions'],'건'),('신호 위반',r['reds'],'건'),
                             ('ACC 비상 모드 진입',r['emergencies'],'회'),('주행 시간',round(r['sim_s'], 2),'s')])
        row = Row(item['name'], item, route_name(r['strip']), outcome(r['end']),
                  {'제어 방식':controller(policy), '시드':r['seed'], '도로 이탈':count, '충돌':r['collisions'], '신호 위반':r['reds']},
                  properties=setup,
                  conditions={'제어 방식':controller(policy), '경로 ID':r['strip'], '실행 ID':r['name'], '제어 방식 ID':policy, '시드':r['seed']},
                  measurements=measurements, files=item['files'])
        row.columns = {'평가':item['stage'], **row.columns}
        row.properties['평가'] = item['stage']+' (읽기 전용)'
        if run.get('model'):
            row.columns['모델'] = catalog.model_name(run['model'])
            row.conditions['모델 파일'] = run['model']
        row.conditions['제어 설정'] = run.get('mppi_args','')
        show_finish(row, r)
        yield row
    if '_parking' in item:
        yield parking(item)
    if '_traffic' in item:
        yield from traffic(item)


class Yard:
    title = '주차 궤적  야드 좌표'
    legend = '<span style="color:#116956">━ 구동축</span>　<span style="color:#bb501a">━ 트레일러 축</span>　┄ 계획'

    def __init__(self, scene, goal, trace, plan):
        if not trace:
            raise ValueError('주차 궤적 기록 대기 중')
        self.scene, self.goal = scene, goal
        self.drive = [(float(s['x']), float(s['y'])) for s in trace]
        self.axle = [(float(s['ax']), float(s['ay'])) for s in trace]
        self.paths = {}
        for s in plan:
            self.paths.setdefault(s['plan'], []).append((float(s['ax']), float(s['ay'])))
        peak = max(range(len(trace)), key=lambda i: abs(float(trace[i]['beta'])))
        self.peak = self.drive[peak]
        self.caption = f"○ 표본 최대 굴절   {trace[peak]['t']} s    {abs(degrees(float(trace[peak]['beta']))):.1f}°"
        self.bounds = self.drive + self.axle + [(p['x'], p['y']) for p in (scene or {}).get('spots', [])]

    def paint(self, p, area):
        box = area.adjusted(16, 16, -16, -16)
        xs, ys = zip(*self.bounds)
        cx, cy = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2
        scale = min(box.width()/max(1, max(xs)-min(xs)), box.height()/max(1, max(ys)-min(ys)))
        def pt(x, y):
            return box.center() + QPointF((x-cx)*scale, (cy-y)*scale)
        def poly(points):
            return QPolygonF([pt(*xy) for xy in points])
        p.setPen(QPen(QColor('#bcc5c8'), 1))
        for edge in (self.scene or {}).get('outlines', []):
            p.drawPolygon(poly(edge))
        p.setBrush(QColor('#e5e8e9'))
        for block in (self.scene or {}).get('blocks', []):
            p.drawPolygon(poly(block))
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor('#656b71'), 1.4, Qt.DashLine))
        for path in self.paths.values():
            p.drawPolyline(poly(path))
        for points, color in [(self.drive, GREEN), (self.axle, ORANGE)]:
            p.setPen(QPen(QColor(color), 2.1))
            p.drawPolyline(poly(points))
            p.setBrush(QColor(color))
            p.drawEllipse(pt(*points[-1]), 3, 3)
        p.setPen(QPen(QColor('#242c30'), 1.5))
        p.setBrush(Qt.white)
        p.drawEllipse(pt(*self.peak), 4, 4)
        if self.goal:
            g = self.goal
            end = pt(g['x'], g['y'])
            direction = QPointF(cos(g['yaw']), -sin(g['yaw']))
            cross = QPointF(direction.y(), -direction.x())
            p.drawLine(end-cross*5, end+cross*5)
            p.drawLine(end, end+direction*14)
            p.drawText(end + QPointF(-12, -8), '목표')
        p.drawText(pt(*self.drive[0])+QPointF(6, -4), '출발')
        p.setPen(QColor('#46565c'))
        p.drawLine(box.bottomLeft(), box.bottomLeft()+QPointF(scale*10, 0))
        p.drawText(box.bottomLeft()+QPointF(0, -4), '10 m')


class Speed:
    title = '속도 응답  km/h'
    legend = '가로축은 시뮬레이션 시간 (s)'

    def __init__(self, samples, stops):
        self.points = samples
        self.stops = [s['t'] for s in stops]
        self.caption = f'첫 정차   {self.stops[0]} s' if stops else '정차 기록 없음'

    def paint(self, p, area):
        box = area.adjusted(33, 16, -16, -26)
        duration = max(self.points[-1][0], 1)
        top = max(10, 10*round(max(v for _,v in self.points)/10+0.5))
        def pt(t, v):
            return QPointF(box.left()+box.width()*t/duration, box.bottom()-box.height()*v/top)
        for i in range(3):
            v = top*i/2
            p.setPen(QColor('#d8dede'))
            p.drawLine(pt(0,v), pt(duration,v))
            p.setPen(QColor('#47545c'))
            p.drawText(pt(0,v)+QPointF(-26,4), f'{v:g}')
            p.drawText(pt(duration*i/2,0)+QPointF(-6,19), f'{duration*i/2:g}')
        p.setPen(QPen(QColor(GREEN), 2))
        p.drawPolyline(QPolygonF([pt(t,v) for t,v in self.points]))
        p.setPen(QPen(QColor(ORANGE), 1.3, Qt.DashLine))
        for t in self.stops:
            p.drawLine(pt(t,0), pt(t,top))

