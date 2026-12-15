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

    @property
    def caption(self):
        folder = self.columns.get('실행 폴더')
        return f'{self.name} · {folder}' if folder else self.name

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
                status = ''
                if '_history' in item:
                    status = '기록 없음'
                    if history:
                        status = self.outcome(item, history[0][2])
                if 'changed' in item:
                    status = '변경 있음' if item['changed'] else '변경 없음'
                entry = Row(item.get('_id', name), item, name, status, note=item.get('_note', ''), files=item['files'])
                if group == '요구사항':
                    entry.name = name+' · '+item['title']
                self.history[entry.key] = history
                entries.append(entry)
            for row in entries:
                self.rows[row.key] = row
                self.names[name].append(row)
                self.groups[group].append(row)
                for tag in item['features']:
                    self.features[tag].append(row)

    @staticmethod
    def outcome(item, status):
        if status == '통과' and item['kind'] == 'GoogleTest':
            return '실행 성공'
        return status

    def links(self, row):
        for role, name, related in self.edges[row.item['name']]:
            for target in self.names[name]:
                yield role, target, related
                if row.group == '구현 파일':
                    for check in self.direct[name]:
                        for test in self.names[check]:
                            yield '시험 · '+target.name, test, False

