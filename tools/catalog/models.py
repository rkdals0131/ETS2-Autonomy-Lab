"""Read-only rows for a single checkout's verification workbench."""
from collections import defaultdict
from dataclasses import dataclass, field

from PySide6.QtCore import QAbstractTableModel, QModelIndex, Qt


TRACE_GROUPS = ('요구사항', '연구 질문', '내부 판정', '회귀 조건', '시험 범위')


@dataclass
class Row:
    key: str
    item: dict
    name: str
    status: str = ''
    columns: dict = field(default_factory=dict)
    question: str = ''
    properties: dict = field(default_factory=dict)
    conditions: dict = field(default_factory=dict)
    measurements: list = field(default_factory=list)
    note: str = ''
    files: dict = field(default_factory=dict)
    plot: object = None
    started: str = ''
    duration: str | float | None = None
    series: tuple = ()
    observation: dict | None = None

    @property
    def caption(self):
        if '제어 방식' in self.columns:
            method = self.columns['제어 방식']
            if self.columns.get('모델'):
                method += ' ' + self.columns['모델']
            return f"{self.name}  {method}  (시드 {self.columns['시드']})"
        return self.name

    @property
    def group(self):
        return self.item['group']


class Table(QAbstractTableModel):
    def __init__(self, rows, headers, values, parent):
        super().__init__(parent)
        self.rows, self.headers, self.values = rows, headers, values

    def rowCount(self, parent=QModelIndex()):
        return 0 if parent.isValid() else len(self.rows)

    def columnCount(self, parent=QModelIndex()):
        return len(self.headers)

    def headerData(self, section, orientation, role=Qt.DisplayRole):
        if orientation == Qt.Horizontal and role == Qt.DisplayRole:
            return self.headers[section]

    def data(self, index, role=Qt.DisplayRole):
        if not index.isValid():
            return None
        value = self.values[index.row()][index.column()]
        if role in (Qt.DisplayRole, Qt.ToolTipRole):
            return str(value) if value not in ('', None) else '—'
        if role in (Qt.TextAlignmentRole, Qt.UserRole):
            try:
                number = float(value)
            except (TypeError, ValueError):
                return str(value) if role == Qt.UserRole else None
            return number if role == Qt.UserRole else Qt.AlignRight | Qt.AlignVCenter


class Index:
    """Bidirectional lookup over the explicit links in one collection."""
    def __init__(self, items, experiments):
        self.groups = defaultdict(list)
        self.names = defaultdict(list)
        self.rows = {}
        self.edges = defaultdict(list)
        self.features = defaultdict(list)
        self.history = {}
        self.direct = defaultdict(list)
        for item in items:
            group, name = item['group'], item['name']
            for role, target, related in item.get('links', []):
                self.edges[name].append((role, target, related))
                self.edges[target].append((role, name, related))
                if not related and group in TRACE_GROUPS:
                    self.direct[name].append(target)
            entries = list(experiments(item))
            if not entries:
                history = sorted(item.get('_history', []), key=lambda rec: rec[0], reverse=True)
                status = item.get('status','')
                if '_history' in item:
                    status = '기록 없음'
                    if history:
                        status = self.outcome(item, history[0][2])
                if 'changed' in item:
                    status = '변경 있음' if item['changed'] else '변경 없음'
                entry = Row(item.get('_id', name), item, name, status, note=item.get('_note', ''), files=item['files'])
                entry.name = item.get('title', name)
                if history and len(history[0]) > 6:
                    entry.measurements = history[0][6]
                self.history[entry.key] = history
                entries.append(entry)
            for row in entries:
                self.rows[row.key] = row
                self.names[name].append(row)
                self.groups[group].append(row)
                for tag in item['features']:
                    self.features[tag].append(row)

        # A single run may verify several requirements or appear under several functions.
        self.branches = defaultdict(dict)
        self.checks = defaultdict(dict)
        for req in self.groups['요구사항']:
            for path in req.item['paths']:
                for depth in range(1, len(path)+1):
                    self.branches[path[:depth]][req.key] = req
            for role, target, related in self.links(req):
                if not related or role in ('비교 실험','주행 평가') or (req.item.get('official') and '_run' in target.item):
                    self.checks[req.key][target.key] = '관련 시험' if related and role not in ('비교 실험','주행 평가') else role
            req.status = ('공식 평가 전용' if req.item.get('official') else
                          '검증 방법 없음' if not self.direct[req.key] else '')
            if any(t.item.get('changed') for _, t, _ in self.links(req)):
                req.status = '재검증 필요'

    def evidence(self, requirements):
        roles = {}
        for req in requirements:
            for key, role in self.checks[req.key].items():
                if key not in roles or roles[key] == '비교 실험':
                    roles[key] = role
        return dict(sorted(roles.items(), key=lambda pair: (pair[1] == '비교 실험', bool(self.rows[pair[0]].measurements))))

    @staticmethod
    def outcome(item, status):
        if status == '통과' and item.get('_note', '').startswith('관찰 실행'):
            return '실행 성공'
        return status

    def links(self, row):
        for role, name, related in self.edges[row.item['name']]:
            for target in self.names[name]:
                yield role, target, related
                if row.group == '구현 파일':
                    for check in self.direct[name] if target.group == '요구사항' else ():
                        for test in self.names[check]:
                            yield '시험 ('+target.name+')', test, False

