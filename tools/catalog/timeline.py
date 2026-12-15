"""Individual test executions, kept separate from the list of test definitions."""
import json
from itertools import chain
from pathlib import Path
from datetime import datetime

import catalog
from models import Row


def local_time(stamp):
    if not stamp:
        return ''
    try:
        return datetime.fromisoformat(stamp).astimezone().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
    except ValueError:
        return stamp


def run_row(path, key, stamp, name, kind, status, duration, series, log='', source=None):
    revision = path.stem.partition('_git-')[2]
    conditions = {'소스 버전':revision} if revision else {}
    item = dict(group='실행 이력', name=source or key, kind=kind, text=log or '', features=[])
    row = Row(key, item, name, status, conditions=conditions, files={'실행 기록':path})
    row.started, row.series, row.duration = stamp, series, float(duration) if duration is not None else None
    row.properties = {'실행 시각':stamp, '실행 방식':kind, **conditions}
    if duration is not None:
        row.measurements.append(('실행 시간',duration,'s'))
    return row


def reports(index):
    definitions = {}
    for entry in index.rows.values():
        for record in entry.item.get('_history', []):
            if len(record) == 6:
                definitions[record[5]] = entry
                break
    for case, history in catalog.results.items():
        entry = definitions.get(case)
        test = '.'.join(filter(None,case)) if case[0] != case[1] else case[1]
        for stamp, path, status, log, duration, _ in history:
            kind = entry.item['kind'] if entry else 'JUnit'
            name = entry.name if entry else test
            token = f'{path.relative_to(catalog.ROOT)}#{test}'
            row = run_row(path, token, local_time(stamp), name, kind, status, duration,
                          (kind,case), log, entry.item['name'] if entry else None)
            row.properties['시험 ID'] = test
            row.conditions['시험 ID'] = test
            row.measurements.insert(0, ('시험 결과',status,''))
            if entry:
                row.files.update(entry.files)
            yield row


def simulations(index):
    from experiments import controller, outcome, route_name, scenario_name
    from dataclasses import replace
    completed = set()
    for path in catalog.OUT.glob('city_*.jsonl'):
        for i, case in records(path):
            run, metrics = case['run'], case['metrics']
            policy = run.get('policy','규칙 기반 제어')
            if policy == 'v3':
                policy = 'v3-hybrid' if '--v3-hybrid' in run.get('mppi_args','').split() else 'v3-raw'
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
                                   '실행 인자':' '.join(run['args']),'제어 설정':run.get('mppi_args','')})
            row.properties.update({'시드':run.get('seed'),'종료 코드':case['exit']})
            if run.get('model'):
                row.conditions['모델 파일'] = run['model']
                row.properties['모델'] = catalog.model_name(run['model'])
            if policy in ('v3-raw','v3-hybrid') and run.get('model'):
                row.observation = run
            for key, label, unit in [('sim_s','주행 시간','s'),('distance_m','주행 거리','m'),
                                     ('collisions','충돌','건'),('red_violations','신호 위반','건'),
                                     ('acc_emergencies','ACC 비상 모드 진입','회')]:
                if key in metrics:
                    row.measurements.append((label,round(metrics[key],3),unit))
            if case['folder']:
                folder = Path(case['folder'])
                completed.add((folder,case['start']))
                if folder.is_relative_to(catalog.ROOT) and (folder/'metrics.json').is_file():
                    row.files['주행 결과'] = folder/'metrics.json'
            yield row

    # Historical batches have actual launch times in the original scheduler log.
    by_folder = {}
    for entry in index.rows.values():
        if '_locked' in entry.item or '_traffic' in entry.item:
            metric = entry.files.get('주행 결과') or entry.files.get('결과')
            if metric:
                by_folder.setdefault(metric.parent.parent,{})[metric.parent.name] = entry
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
