"""The navigation tree, filters and comparisons shared by Qt and the command line."""
import catalog
import timeline
from experiments import experiments
from models import Index, TRACE_GROUPS


# Raw JUnit keys remain the join keys for comparison and are available on hover.
METRIC_LABELS = {
    'stop_request_delay_s': '최초 관측부터 정지 요청까지',
    'planned_bumper_clearance_m': '목표 정지 위치에서 앞범퍼와 기둥 사이 거리',
    'adjusted_cap_kmh': '보정 적용 시 속도 상한',
    'unadjusted_cap_kmh': '보정 해제 시 속도 상한',
    'p50_ms': '연산 시간 중앙값', 'p99_ms': '연산 시간 p99',
    'max_ms': '최대 연산 시간', 'mean_ms': '평균 연산 시간',
    'continuous_p50_ms': '연속 추론 중앙값', 'continuous_p99_ms': '연속 추론 p99',
    'continuous_max_ms': '최대 연속 추론 시간', 'paced_10hz_p99_ms': '10 Hz 추론 p99',
    'vram_delta_mib': 'GPU 메모리 증가량', 'nonfinite_count': 'NaN 또는 무한대가 포함된 출력 횟수',
    'random_weights': '무작위 가중치 사용 (1이면 사용)',
}


def load():
    items, inputs = catalog.collect()
    index = Index(items, experiments)
    index.timeline = timeline.load(index)
    return Views(index), inputs


class Views:
    def __init__(self, index):
        self.index = index
        self.tree, self.lists = {}, {}

        def node(parent, key, title, rows):
            self.tree[key] = (parent, title, False)
            self.lists[key] = rows
            return key

        def branch(key, title, rows, expanded=True):
            self.tree[key] = (None, title, expanded)
            self.lists[key] = rows
            return key

        requirements = index.groups['요구사항']
        self.scopes, self.roles = {}, {}

        def scope(root, key, title, reqs):
            self.scopes[key] = reqs
            evidence = index.evidence(reqs)
            self.roles[key] = evidence
            rows = [index.rows[k] for k in evidence]
            return node(root, key, title, rows)

        tests = [*index.groups['검사 구현'], *index.groups['CTest 등록']]
        gaps = index.groups['주행 시나리오']
        changed = [r for r in requirements if r.status == '재검증 필요']
        def summary(parent, key, label, rows):
            return node(parent, key, f'{label}  ({len(rows)})', rows)

        root = branch('요구사항', f'요구사항별 검증  ({len(requirements)})', requirements)
        summary(root, '연결', '시험 연결됨', [r for r in requirements if index.direct[r.key]])
        summary(root, '누락', '검증 방법 없음', [r for r in requirements if r.status == '검증 방법 없음'])
        summary(root, '재검증', '재검증 필요', changed)
        summary(root, '공식', '공식 평가 전용', [r for r in requirements if r.item.get('official')])
        scope(root, '기능', '연결된 시험과 실험 전체', requirements)
        self.req_views = {}
        self.direct_checks = {req.key: {t.key: role for role, t, related in index.links(req) if not related}
                              for req in requirements}
        roles = {role for checks in self.direct_checks.values() for role in checks.values()}
        self.check_columns = [*catalog.LEVELS, *sorted(roles.difference(catalog.LEVELS))]
        for path, matched in index.branches.items():
            parent = root if len(path) == 1 else '기능/'+'/'.join(path[:-1])
            key = '기능/'+'/'.join(path)
            it = scope(parent, key, path[-1], list(matched.values()))
            for req in matched.values():
                if path in req.item['paths']:
                    self.req_views.setdefault(req.key, key+'/'+req.key)
                    scope(it, key+'/'+req.key, req.name, [req])

        scenarios = [r for r in index.rows.values() if '_traffic' in r.item or '_parking' in r.item]
        scenario = branch('시나리오', '주행 시나리오', scenarios + gaps, False)
        summary(scenario, '계획', '실행 기록 없음', [r for r in scenarios if r.status == '계획만 있음'])
        for state in sorted({r.status for r in gaps}):
            summary(scenario, '조건/'+state, state, [r for r in gaps if r.status == state])
        records = index.groups['공식 평가']
        official = branch('분류/공식 평가', f'공식 평가 기록 (읽기 전용)  ({len(records)})', records, False)
        for req in requirements:
            if req.item.get('official'):
                subset = [r for _,r,_ in index.links(req) if '_locked' in r.item]
                summary(official, '기록/'+req.key, req.caption, subset)
        branch('이력', '실행 이력', list(index.timeline.values()))
        review = branch('시험', f'시험 현황  ({len(tests)})', tests)
        axes = [('서브시스템별','subsystem'), ('검증 수준별','level')]
        for axis, field in axes:
            parent = node(review, '시험/'+axis, axis, tests)
            values = sorted({t.item[field] for t in tests}) if field == 'subsystem' else catalog.LEVELS
            for value in values:
                subset = [t for t in tests if t.item.get(field)==value]
                key = summary(parent, '시험/'+axis+'/'+value, value, subset)
                if field == 'subsystem':
                    for level in catalog.LEVELS:
                        rows = [t for t in subset if t.item.get('level')==level]
                        if rows:
                            summary(key, key+'/'+level, level, rows)
            if field == 'level':
                unknown = [t for t in tests if not t.item.get('level')]
                if unknown:
                    summary(parent, '시험/미지정', '수준 미지정', unknown)
        for state in ('통과', '실패', '실행 오류', '건너뜀', '기록 없음'):
            summary(review, '상태/'+state, state, [t for t in tests if t.status == state])
        pending = [t for t in tests if t.item.get('classification')=='파일 단위 설명']
        by_source = summary(review, '파일 설명', '개별 목적 검토', pending)
        sources = {}
        for t in pending:
            path = t.files.get('시험 소스') or t.files['빌드 설정']
            sources.setdefault(path, []).append(t)
        for path, rows in sorted(sources.items()):
            name = path.parent.name + '/' + path.name
            summary(by_source, '검토/'+path.relative_to(catalog.ROOT).as_posix(), name, rows)
        summary(review, '미분류', '목적 설명 없음', [t for t in tests if t.item.get('classification')=='미분류'])
        library = branch('전체', '전체 자료', list(index.rows.values()), False)
        code = {'과거 시험': '과거 시험', '검사 구현': '개별 시험', 'CTest 등록': '빌드에 등록된 시험',
                '테스트 소스 후보': '시험 소스 파일', '구현 파일': '구현 파일 변경 여부'}
        def groups(key, title, names):
            root = node(library, key, title, [r for g in names for r in index.groups[g]])
            for g in names:
                if index.groups[g]:
                    node(root, '분류/'+g, code.get(g,g), index.groups[g])
        groups('실험', '전체 실험', [g for g in index.groups if g not in TRACE_GROUPS and g not in code and g not in ('주행 시나리오','공식 평가')])
        node(library, '추적표', '시험 목적과 기준',
             [r for r in index.rows.values() if r.group in TRACE_GROUPS and r.group != '요구사항'])
        groups('코드', '시험과 구현 코드', code)
        linked = self.roles['기능']
        node('코드', '미연결', '요구사항과 연결되지 않은 시험',
             [r for g in ('검사 구현','CTest 등록') for r in index.groups[g] if r.key not in linked])

    def filter_value(self, view, row):
        if view in self.scopes:
            return self.roles[view][row.key]
        if view == '요구사항':
            if row.item.get('official'):
                return '공식 평가 전용'
            return '시험 연결됨' if self.direct_checks[row.key] else '검증 방법 없음'
        if view == '추적표':
            return row.group
        if view == '분류/테스트 소스 후보':
            return row.item['kind']
        return row.status

    def select(self, view, query='', status='', series=()):
        query = query.strip().casefold()
        entries = self.lists[view]
        rows = []
        for r in entries:
            if view == '이력' and series and r.series != series:
                continue
            if view == '요구사항' and status == '실패':
                if not any(self.index.rows[k].status == '실패' for k in self.direct_checks[r.key]):
                    continue
            elif status and (status not in r.item['features'] if view == '전체' else self.filter_value(view, r) != status):
                continue
            if query:
                words = ' '.join([r.name, r.key, r.status, r.item['name'], r.item.get('parent',''), r.question, r.item['kind'], r.item['text'],
                                  *r.item['features'], *r.item.get('basis', []), r.item.get('command',''),
                                  r.item.get('scope',''), r.item.get('purpose',''), r.item.get('level') or '',
                                  r.item.get('subsystem',''), *r.item.get('modules',[]), str(r.conditions), str(r.columns)]).casefold()
                if view in self.scopes:
                    words += ' ' + ' '.join(req.name + ' ' + req.key for req in self.scopes[view]
                                              if r.key in self.index.checks[req.key]).casefold()
                if query not in words and not any(
                        query in (name+' '+METRIC_LABELS.get(name,'')).casefold()
                        for name, _, _ in r.measurements):
                    continue
            rows.append(r)
        return rows

    def table(self, view, rows):
        entries = self.lists[view]
        cols = list(dict.fromkeys(k for r in entries for k in r.columns))
        if view == '이력':
            headers = ['시험 또는 주행', '기록 시각', '결과', '소요 시간 (초)']
            values = [[r.name, r.started, r.status, r.duration] for r in rows]
        elif view in ('시험','파일 설명','미분류') or view.startswith(('검토/','상태/','시험/')):
            headers = ['시험', '검증 수준', '실행기', '결과', '최근 실행']
            values = [[r.caption, r.item.get('level'), r.item['kind'], r.status,
                       self.index.history[r.key][0][0][:19].replace('T',' ') if self.index.history.get(r.key) else '']
                      for r in rows]
        elif view in self.scopes:
            headers = ['시험 또는 실험', '구분', '결과']
            roles = self.roles[view]
            values = [[r.name if '_locked' in r.item else r.caption, roles[r.key], r.status] for r in rows]
            if any('_locked' in r.item for r in entries):
                headers.extend(['평가','제어 방식','모델','시드','도로 이탈','충돌','신호 위반'])
                for data, r in zip(values, rows):
                    data.extend(r.columns.get(k) for k in headers[3:])
            elif entries and all('도로 이탈' in r.columns for r in entries):
                headers.append('도로 이탈 (건)')
                for data, r in zip(values, rows):
                    data.append(r.columns.get('도로 이탈'))

        elif cols and all(r.group == entries[0].group for r in entries):
            headers = ['경로' if '_locked' in entries[0].item else '시험 조건', '결과', *cols]
            values = [[r.name, r.status, *(r.columns.get(k) for k in cols)] for r in rows]
        elif view == '시나리오' or view.startswith('조건/'):
            headers = ['주행 조건','영역','결과 또는 검토 상태']
            values = [[r.caption, r.item['kind'] if r.group == '주행 시나리오' else r.group, r.status] for r in rows]
        elif view == '분류/구현 파일':
            headers = ['구현 파일', '변경 여부', '관련 시험']
            values = [[r.name, r.status, len({t.key for _,t,related in self.index.links(r) if not related})] for r in rows]
        elif view == '요구사항':
            headers = ['요구사항', *(level.removesuffix(' 시험').removesuffix(' 시뮬레이션').removesuffix(' 평가')
                                   for level in self.check_columns), '실패']
            values = []
            for req in rows:
                checks = self.direct_checks[req.key]
                counts = [sum(role == level for role in checks.values()) for level in self.check_columns]
                failed = sum(self.index.rows[k].status == '실패' for k in checks)
                values.append([req.name, *counts, failed])
        elif view == '추적표':
            headers = ['시험 목적', '구분', '연결된 시험 수']
            values = [[r.name, r.group, sum(not related for _, _, related in self.index.links(r))] for r in rows]
        else:
            headers = ['항목']
            values = [[r.caption] for r in rows]
            if len({r.item['kind'] for r in entries}) > 1:
                headers.append('구분')
                for values_row, r in zip(values, rows):
                    values_row.append(r.item['kind'])
            if any(r.status for r in entries):
                headers.append('상태')
                for values_row, r in zip(values, rows):
                    values_row.append(r.status)
            if any('_history' in r.item for r in entries):
                headers.append('이력')
                for values_row, r in zip(values, rows):
                    values_row.append(len(self.index.history.get(r.key, [])) if '_history' in r.item else '')
        return headers, values

    def properties(self, row):
        links = list(self.index.links(row))
        props = dict(row.properties)
        if '_history' in row.item:
            props['시험 도구'] = row.item['kind']
            if row.item['name'] != row.name:
                props['시험 ID'] = row.item['name']
            if history := self.index.history.get(row.key):
                props['최근 실행'] = history[0][0][:19].replace('T',' ')
        if row.question:
            props = {'목적':row.question, **props}
        if row.note and row.note != row.item.get('purpose'):
            props['기록'] = row.note
        if not props and row.item['features'] and row.group != '요구사항':
            props['기능'] = ', '.join(row.item['features'])
        if row.item.get('classification'):
            props['서브시스템'] = row.item['subsystem']
            if row.item.get('level'):
                props['검증 수준'] = row.item['level']
            props['시험 실행'] = row.item['command']
            if row.item.get('scope') and row.item['classification'] == '파일 단위 설명':
                props['시험 파일 설명'] = row.item['scope']
            elif row.item.get('purpose') and row.item['purpose'] != row.name:
                props['시험 목적'] = row.item['purpose']
        if row.group == '요구사항':
            if row.status:
                props['검증 상태'] = row.status
            props['ID'] = row.key
            if any(not related and t.item.get('_run') for _, t, related in links):
                props['시험 실행'] = 'pixi run verify '+row.key
            props['분류'] = '\n'.join(' → '.join(path) for path in row.item['paths'])
            props['기준'] = row.item['text']
            if row.item.get('basis'):
                props['참고 자료'] = '\n'.join(row.item['basis'])
            if not row.item.get('official') and not any(not related for _, _, related in links):
                props['연결된 시험'] = '없음'
        elif not links and not row.series:
            props['관련 항목'] = '없음'
        return props


def source(row):
    if row.group == '테스트 소스 후보':
        try:
            return row.files['시험 소스'].read_text(encoding='utf-8-sig',errors='replace')
        except OSError as error:
            return str(error)
    return '' if row.group == '요구사항' else row.item['text']


def compatible(row, pin):
    if not row or not pin or row.key == pin.key:
        return False
    return row.series == pin.series if row.series or pin.series else row.group == pin.group


def differences(ref, r):
    baseline = {(label, unit): v for label,v,unit in ref.measurements}
    current = {(label, unit): v for label,v,unit in r.measurements}
    rows = []
    for label, unit in current | baseline:
        old = baseline.get((label, unit), '')
        value = current.get((label, unit), '')
        delta = catalog.measurement_delta(old, value)
        rows.append([label,old,value,delta,unit])
    return rows


def conditions(ref, r):
    keys = dict.fromkeys([*ref.conditions, *r.conditions])
    return [(k,ref.conditions.get(k),r.conditions.get(k),
             '미확인' if ref.conditions.get(k) is None or r.conditions.get(k) is None else
             '변경' if ref.conditions.get(k) != r.conditions.get(k) else '동일') for k in keys]
