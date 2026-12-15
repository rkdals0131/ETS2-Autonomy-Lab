"""Individual test executions, kept separate from the list of test definitions."""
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
    row.started, row.series, row.duration = stamp, series, float(duration) if duration else None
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


def load(index):
    runs = sorted(reports(index), key=lambda row: row.started, reverse=True)
    return {row.key:row for row in runs}
