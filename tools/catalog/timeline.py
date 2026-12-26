"""Individual test executions, kept separate from the list of test definitions."""
import json
from itertools import chain
from pathlib import Path
from datetime import datetime

if __package__:
    from . import catalog
    from .models import Row
    from .experiments import controller, outcome, route_name, show_finish, scenario_name
else:
    import catalog
    from models import Row
    from experiments import controller, outcome, route_name, show_finish, scenario_name


def local_time(stamp):
    if not stamp:
        return ''
    try:
        return datetime.fromisoformat(stamp).astimezone().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
    except ValueError:
        return stamp


def run_row(path, key, stamp, name, kind, status, duration, series, log='', source=None):
    revision = path.stem.partition('_git-')[2].replace('-dirty',' (수정 있음)')
    conditions = {'소스 버전':revision} if revision else {}
    item = dict(group='실행 이력', name=source or key, kind=kind, text=log or '', features=[])
    row = Row(key, item, name, status, conditions=conditions, files={'실행 기록':path})
    row.started, row.series, row.duration = stamp, series, float(duration) if duration is not None else None
    row.properties = {'실행 시각':stamp, '실행 방식':kind, **conditions}
    if duration is not None:
        row.measurements.append(('전체 소요 시간',duration,'s'))
    return row


def reports(index):
    definitions = {}
    for entry in index.rows.values():
        for record in entry.item.get('_history', []):
            if len(record) >= 6:
                definitions[record[5]] = entry
                break
    for case, history in catalog.results.items():
        entry = definitions.get(case)
        test = '.'.join(filter(None,case)) if case[0] != case[1] else case[1]
        for stamp, path, status, log, duration, _, metrics in history:
            kind = entry.item['kind'] if entry else 'JUnit'
            name = entry.name if entry else test
            token = f'{path.relative_to(catalog.ROOT)}#{test}'
            row = run_row(path, token, local_time(stamp), name, kind, status, duration,
                          (kind,case), log, entry.item['name'] if entry else None)
            row.properties['시험 ID'] = test
            row.conditions['시험 ID'] = test
            row.measurements[:0] = [('시험 결과',status,''), *metrics]
            if entry:
                row.files.update(entry.files)
            yield row


def archived(exclude):
    candidates = []
    base = catalog.watch(catalog.SIM_OUT/'development')
    for d in base.iterdir() if base.is_dir() else ():
        if not d.is_dir() or not catalog.development(d.resolve()) or d.name.casefold() in ('portfolio','포트폴리오','verification','interactive','observations'):
            continue
        if d.name.startswith('batch-') or d in exclude:
            continue
        metric = catalog.watch(d/'metrics.json')
        if metric.is_file():
            try:
                m = json.loads(metric.read_text(encoding='utf8'))
            except json.JSONDecodeError:
                continue
            if 'end_reason' not in m:
                continue
            row = run_row(metric, str(metric), timestamp(metric.stat().st_mtime), d.name, '결과 파일',
                          outcome(m['end_reason']), m.get('wall_s'), ('metrics',d.name))
            row.properties['파일 저장 시각'] = row.properties.pop('실행 시각')
            row.conditions['시드'] = m.get('seed')
            row.measurements += [('주행 시간',m.get('sim_s'),'s'),('충돌',m.get('collisions'),'건'),
                                 ('신호 위반',m.get('red_violations'),'건')]
            yield row
        if (d/'plan.json').exists() or (d/'run_times.jsonl').exists():
            candidates.append((d/'plan.json',d))
    # Older viewer batches may have timings and measurements but no recorded inputs.
    interactive = catalog.watch(catalog.SIM_OUT/'interactive')
    for folder in sorted(interactive.glob('*')):
        if not folder.is_dir() or folder in exclude or not catalog.development(folder.resolve()):
            continue
        plan = catalog.watch(folder/'plan.json')
        if plan.is_file():
            candidates.append((plan, folder))
            continue
        times = catalog.watch(folder/'run_times.jsonl')
        if not times.is_file():
            continue
        for i, t in records(times):
            name = t['name']
            if not catalog.development(name) or Path(name).name != name or name in ('', '.', '..'):
                continue
            metric = catalog.watch(folder/name/'metrics.json')
            if not metric.is_file():
                continue
            m = json.loads(metric.read_text(encoding='utf8'))
            key = times.relative_to(catalog.ROOT).as_posix()+f'#{i}'
            status = '실행 오류' if t['exit'] else outcome(m['end_reason'])
            row = run_row(times, key, timestamp(t['start']), name, '주행 기록', status,
                          t['wall_s'], ('metrics',name))
            row.files['주행 결과'] = metric
            row.conditions.update({'시드':m.get('seed'), '실행 명령':m.get('policy',{}).get('command')})
            row.measurements.extend([('주행 시간',m.get('sim_s'),'s'),('충돌',m.get('collisions'),'건'),
                                     ('신호 위반',m.get('red_violations'),'건')])
            yield row
    for plan, folder in candidates:
        if folder in exclude or 'portfolio' in folder.parts or '포트폴리오' in folder.parts:
            continue
        if not plan.is_file():
            continue
        data = catalog.read_plan(catalog.watch(plan))
        times = catalog.watch(folder/'run_times.jsonl')
        timing = {t['name']:t for _,t in records(times)} if times.exists() else {}
        summary = catalog.watch(folder/'summary.json')
        results = {}
        if summary.exists():
            results = {r['name']:r for r in json.loads(summary.read_text(encoding='utf8')).get('rows',[])}
        for run in data['runs']:
            name = run['name']
            metric = folder/name/'metrics.json'
            if not metric.is_relative_to(catalog.ROOT) or '..' in metric.parts:
                continue
            t = timing.get(name)
            r = results.get(name)
            if not t and not metric.is_file():
                catalog.watch(metric)
                continue
            if r is None and metric.is_file():
                try:
                    r = json.loads(metric.read_text(encoding='utf8'))
                except json.JSONDecodeError:
                    catalog.watch(metric)
                    continue
            r = r or {}
            status = '실행 오류' if t and t['exit'] else outcome(r.get('end',r.get('end_reason','기록 없음')))
            start = t['start'] if t else metric.stat().st_mtime
            route = run.get('strip',name)
            policy = run.get('policy','')
            if policy == 'neural':
                policy = 'neural-limited' if '--safety-limits' in run.get('neural_args','').split() else 'neural-only'
            label = route_name(route)+'  '+controller(policy)
            key = str(folder.relative_to(catalog.ROOT))+'/'+name
            row = run_row(times if t else metric, key, timestamp(start), label, '시뮬레이션' if t else '결과 파일',
                          status,t.get('wall_s') if t else r.get('wall_s'),('city',route,run.get('case')))
            if not t:
                row.properties['파일 저장 시각'] = row.properties.pop('실행 시각')
            row.files['실행 계획'] = plan
            row.conditions.update({'실행 ID':name, '경로 ID':route, '시드':run.get('seed'),
                                   '모델 파일':run.get('model'), '제어 설정':run.get('neural_args','')})
            if run.get('model'):
                row.properties['모델'] = catalog.model_name(run['model'])
            if run.get('policy')=='neural' and run.get('model'):
                row.observation = run
            if metric.is_file():
                row.files['주행 결과'] = metric
            if name in results and 'sim_end' in r and not (t and t['exit']):
                show_finish(row,r)
                row.files['결과 집계'] = summary
            row.measurements.extend([('주행 시간',r.get('sim_s'),'s'),('충돌',r.get('collisions'),'건'),
                                     ('신호 위반',r.get('reds',r.get('red_violations')),'건')])
            yield row


def simulations(index):
    from dataclasses import replace
    completed = set()
    plans = {}
    for row in index.groups['주변 차량에 따른 반응']:
        for recipe, _, _, _ in row.item['_traffic'][1]:
            if row.conditions['실행 ID'] == recipe['name']:
                plans.setdefault(recipe['name'], []).append((row, recipe))
    for path in catalog.OUT.glob('city_dev_*.jsonl'):
        for i, case in records(path):
            run, metrics = catalog.recorded_names.run(case['run']), case['metrics']
            policy = run.get('policy','규칙 기반 제어')
            if policy == 'neural':
                policy = 'neural-limited' if '--safety-limits' in run.get('neural_args','').split() else 'neural-only'
            route = run.get('strip') or run['name']
            kind = {'gui':'GUI','capture':'녹화','headless':'시뮬레이션'}[case['mode']]
            status = '실행 오류' if case['error'] else outcome(metrics['end_reason'])
            if not case['error'] and metrics['end_reason']=='timeout' and run.get('study'):
                status = f"{metrics['sim_s']:g}초 관찰"
            scenario = scenario_name(run.get('case',''))
            name = '  '.join(filter(None,[route_name(route),scenario,controller(policy)]))
            row = run_row(path, f'{path.name}#{i}', timestamp(case['start']), name, kind, status,
                          case['seconds'],('city',route,run.get('case')),case['error'])
            row.conditions.update({'실행 ID':run['name'],'시드':run.get('seed'),'제어 방식':controller(policy),
                                   '실행 인자':' '.join(run['args']),'제어 설정':run.get('neural_args','')})
            row.properties['시드'] = run.get('seed')
            if metrics.get('end_reason'):
                row.properties['시뮬레이터 종료 사유'] = outcome(metrics['end_reason'])
            if case['exit']:
                row.properties['종료 코드'] = case['exit']
            if run.get('model'):
                row.conditions['모델 파일'] = run['model']
                row.properties['모델'] = catalog.model_name(run['model'])
            if policy in ('neural-only','neural-limited') and run.get('model'):
                row.observation = run
            for key, label, unit in [('sim_s','주행 시간','s'),('distance_m','주행 거리','m'),
                                     ('collisions','충돌','건'),('red_violations','신호 위반','건'),
                                     ('acc_emergencies','ACC 비상 모드 진입','회')]:
                if key in metrics:
                    row.measurements.append((label,round(metrics[key],3),unit))
            for target, recipe in plans.get(run['name'], ()):
                if not catalog.same_run(run, recipe) or metrics.get('seed',run.get('seed')) != run.get('seed'):
                    continue
                row.files['실행 계획'] = target.files['실행 계획']
                if target.status == '계획만 있음' or target.started and target.started < row.started:
                    target.started, target.status = row.started, row.status
                    target.measurements = row.measurements.copy()
                    target.files['실행 기록'] = path
                    target.properties['실행 시각'] = row.started
            if case['folder']:
                folder = Path(case['folder'])
                completed.add((folder,case['start']))
                if folder.is_relative_to(catalog.ROOT) and (folder/'metrics.json').is_file():
                    row.files['주행 결과'] = folder/'metrics.json'
            yield row

    # Historical batches have actual launch times in the original scheduler log.
    by_folder = {}
    for entry in index.rows.values():
        if '_traffic' in entry.item:
            metric = entry.files.get('주행 결과') or entry.files.get('결과')
            if metric:
                by_folder.setdefault(metric.parent.parent,{})[metric.parent.name] = entry
    yield from archived(set(by_folder) | {d.parent for d,_ in completed})
    for directory, entries in by_folder.items():
        times = catalog.watch(directory/'run_times.jsonl')
        if not times.is_file():
            continue
        for name, t in {t['name']:t for _,t in records(times)}.items():
            if name not in entries or (directory/name,t['start']) in completed or t['exit']:
                continue
            entry = entries[name]
            run = entry.observation or {}
            series = ('city',run.get('strip',entry.conditions.get('경로 ID')),run.get('case'))
            yield replace(entry, key='history/'+entry.key, name=entry.caption, columns={},
                          started=timestamp(t['start']), duration=t['wall_s'], series=series,
                          measurements=[('실행 시간',t['wall_s'],'s'),*entry.measurements],
                          files={**entry.files,'실행 시간':times})


def records(path):
    with catalog.watch(path).open(encoding='utf8') as stream:
        for i, line in enumerate(stream):
            if line.endswith('\n'):
                yield i, json.loads(line)


def timestamp(start):
    return datetime.fromtimestamp(start).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]


def load(index):
    runs = sorted(chain(simulations(index), reports(index)), key=lambda r: r.started, reverse=True)
    return {r.key:r for r in runs}
