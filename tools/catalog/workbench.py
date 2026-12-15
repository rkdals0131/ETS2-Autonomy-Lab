"""Interactive verification explorer. Opening a view never executes a test."""
import os
import json
from uuid import uuid4
import sys
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import (QEvent, QFileSystemWatcher, QSettings, QSignalBlocker,
                            QSortFilterProxyModel, QThread, QTimer, Qt, QUrl, Signal)
from PySide6.QtGui import (QColor, QDesktopServices, QKeySequence, QPainter,
                           QShortcut)
from PySide6.QtWidgets import (QAbstractItemView, QApplication, QComboBox, QHBoxLayout,
    QHeaderView, QLabel, QLineEdit, QMainWindow, QPushButton, QSizePolicy, QSplitter,
    QMessageBox, QStackedWidget, QTabBar, QTableView, QTableWidget, QTableWidgetItem, QPlainTextEdit, QToolBar,
    QTreeWidget, QTreeWidgetItem, QVBoxLayout, QWidget)

import catalog
import workspace
from workspace import METRIC_LABELS
from experiments import PROJECT
from models import Table, TRACE_GROUPS


class Reader(QThread):
    ready = Signal(object, object)
    failed = Signal(str)

    def run(self):
        try:
            views, inputs = workspace.load()
            paths = set()
            for path in inputs:
                if path.exists():
                    paths.add(str(path))
                parent = path.parent
                while not parent.exists() and parent.is_relative_to(catalog.ROOT):
                    parent = parent.parent
                if parent.is_relative_to(catalog.ROOT) and parent != catalog.ROOT/'.git':
                    paths.add(str(parent))
            self.ready.emit(views, paths)
        except Exception as exc:
            self.failed.emit(f'{type(exc).__name__} / {exc}')


class RequirementTable(Table):
    def headerData(self, section, orientation, role=Qt.DisplayRole):
        if role == Qt.ToolTipRole and orientation == Qt.Horizontal and 0 < section < self.columnCount()-1:
            return self.parent().check_columns[section-1]
        return super().headerData(section, orientation, role)

    def data(self, index, role=Qt.DisplayRole):
        if index.isValid() and index.column():
            count = self.values[index.row()][index.column()]
            if role == Qt.UserRole:
                return count
            if role == Qt.TextAlignmentRole:
                return Qt.AlignCenter
            if role in (Qt.DisplayRole, Qt.ToolTipRole) and not count:
                return ''
            if role == Qt.ForegroundRole and index.column() == self.columnCount()-1:
                return QColor('#ac2918')
        return super().data(index, role)


class RunList(QTableView):
    tab_step = Signal(int)

    def keyPressEvent(self, event):
        if event.key() in (Qt.Key_Left, Qt.Key_Right) and not event.modifiers():
            self.tab_step.emit(1 if event.key() == Qt.Key_Right else -1)
        else:
            super().keyPressEvent(event)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.fit_title()

    def fit_title(self):
        if self.model() and self.model().columnCount():
            used = sum(self.columnWidth(i) for i in range(1, self.model().columnCount()))
            self.setColumnWidth(0, max(180, self.viewport().width()-used))


class Plot(QWidget):
    def __init__(self):
        super().__init__()
        self.chart = None
        self.setMinimumHeight(125)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def paintEvent(self, event):
        if self.chart is None:
            return
        with QPainter(self) as p:
            p.setRenderHint(QPainter.Antialiasing)
            p.setClipRect(self.rect())
            self.chart.paint(p, self.rect().toRectF())


def panel(horizontal=False, margin=0, space=0):
    widget = QWidget()
    layout = QHBoxLayout(widget) if horizontal else QVBoxLayout(widget)
    layout.setContentsMargins(margin, margin, margin, margin)
    layout.setSpacing(space)
    return widget, layout


def title(text):
    label = QLabel(text)
    label.setObjectName('section')
    return label


def button(label, slot, hint=''):
    b = QPushButton(label)
    b.setToolTip(hint)
    b.clicked.connect(slot)
    b.setAutoDefault(False)
    return b


def table_setup(view):
    view.verticalHeader().hide()
    view.verticalHeader().setDefaultSectionSize(31)
    view.horizontalHeader().setMinimumSectionSize(50)
    view.horizontalHeader().setHighlightSections(False)
    view.setEditTriggers(QAbstractItemView.NoEditTriggers)
    view.setSelectionBehavior(QAbstractItemView.SelectRows)
    view.setSelectionMode(QAbstractItemView.SingleSelection)
    view.setHorizontalScrollMode(QAbstractItemView.ScrollPerPixel)
    view.setShowGrid(False)
    view.setAlternatingRowColors(True)


def populate(view, headers, rows, numeric=(), stretch=0):
    view.clearContents()
    view.setColumnCount(len(headers))
    view.setHorizontalHeaderLabels(headers)
    view.setRowCount(len(rows))
    for i, row in enumerate(rows):
        for j, val in enumerate(row):
            text = str(val) if val not in ('', None) else '—'
            cell = QTableWidgetItem(text)
            cell.setToolTip(text)
            if j in numeric and isinstance(val, float):
                cell.setText(f'{val:.6g}')
            if j in numeric:
                cell.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
            view.setItem(i, j, cell)
    header = view.horizontalHeader()
    header.setSectionResizeMode(QHeaderView.Interactive)
    view.resizeColumnsToContents()
    for col in range(len(headers)):
        view.setColumnWidth(col, min(view.columnWidth(col) + 20, 320))
    if stretch == -1:
        stretch = len(headers)-1
        view.setColumnWidth(0, max(185, view.columnWidth(0)))
        for col in range(len(headers)):
            alignment = Qt.AlignRight if col in numeric else Qt.AlignLeft
            view.horizontalHeaderItem(col).setTextAlignment(alignment | Qt.AlignVCenter)
    header.setSectionResizeMode(stretch, QHeaderView.Stretch)
    view.resizeRowsToContents()


def open_file(path):
    path = path.resolve()
    if not path.is_relative_to(catalog.ROOT) or not path.is_file():
        return
    if path.suffix == '.gz':
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(path.parent)))
    else:
        from PySide6.QtCore import QProcess
        QProcess.startDetached(str(Path(os.environ['SystemRoot'])/'System32/notepad.exe'), [str(path)])


class Workbench(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(f'{PROJECT}   |   검증 워크벤치')
        area = self.screen().availableGeometry()
        self.resize(min(area.width()-24, 1440), min(area.height()-48, 880))
        self.settings = QSettings('AutonomyLab', PROJECT+'Verification')
        self.index = self.row = self.pin = None
        self.view = self.settings.value('view', '요구사항')
        self.selected = self.settings.value('key', '')
        self.back_stack = []
        self.widths = {}
        self.pending = self.closing = False
        self.reader = Reader(self)
        self.reader.ready.connect(self.loaded)
        self.reader.failed.connect(self.failed)
        self.reader.finished.connect(self.finished)
        QApplication.instance().aboutToQuit.connect(self.reader.wait)
        self.watcher = QFileSystemWatcher(self)
        self.timer = QTimer(self, singleShot=True)
        self.timer.timeout.connect(self.refresh)
        self.watcher.fileChanged.connect(self.changed)
        self.watcher.directoryChanged.connect(self.changed)

        body, layout = panel()
        self.setCentralWidget(body)
        bar, tools = panel(True, 7, 7)
        bar.setObjectName('bar')
        logo = QLabel(f'  {PROJECT}  ')
        logo.setObjectName('brand')
        self.back = button('이전', self.go_back, 'Alt + ←')
        self.back.setEnabled(False)
        self.pin_button = button('비교 기준 고정', self.pin_row, '같은 실험의 조건과 측정값 비교')
        self.pin_button.setEnabled(False)
        self.copy_button = button('관측값 복사', self.copy_observation, '기록과 출처를 Markdown으로 복사합니다')
        self.copy_button.setEnabled(False)
        self.observe = button('시뮬레이터 열기', self.observe_run, '선택한 주행 조건으로 새 시뮬레이션을 시작합니다')
        self.observe.hide()
        self.pin_text = QLabel()
        self.pin_text.setTextFormat(Qt.PlainText)
        self.pin_text.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.state = QLabel('원본 조회 중')
        for w in [logo, self.back, self.pin_button, self.copy_button, self.observe, self.pin_text, self.state, button('새로고침  F5', self.refresh)]:
            tools.addWidget(w, 1 if w is self.pin_text else 0)
        layout.addWidget(bar)
        self.split = QSplitter(Qt.Horizontal)
        self.split.setChildrenCollapsible(False)
        layout.addWidget(self.split, 1)
        left, nav = panel()
        nav.addWidget(title('탐색'))
        self.search = QLineEdit()
        self.search.setPlaceholderText('목록 검색   Ctrl+F')
        self.search.setClearButtonEnabled(True)
        self.search.textChanged.connect(self.filter_rows)
        nav.addWidget(self.search)
        self.tree = QTreeWidget()
        self.tree.setHeaderHidden(True)
        self.tree.setIndentation(18)
        self.tree.setUniformRowHeights(True)
        self.tree.setHorizontalScrollMode(QAbstractItemView.ScrollPerPixel)
        self.tree.currentItemChanged.connect(self.select_view)
        nav.addWidget(self.tree)
        left.setMinimumWidth(205)
        self.split.addWidget(left)

        self.middle = QSplitter(Qt.Vertical)
        self.middle.setChildrenCollapsible(False)
        top, listing = panel()
        heading, line = panel(True, 4, 6)
        heading.setObjectName('strip')
        self.path = QLabel()
        self.path.setObjectName('path')
        self.path.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        line.addWidget(self.path, 1)
        self.filter = QComboBox()
        self.filter.setMinimumWidth(133)
        self.filter.currentIndexChanged.connect(self.filter_rows)
        line.addWidget(self.filter)
        self.same = QPushButton('같은 시험만')
        self.same.setCheckable(True)
        self.same.clicked.connect(self.match_series)
        self.same.hide()
        self.series = ()
        line.addWidget(self.same)
        self.spec_button = button('요구사항 보기', self.open_spec)
        line.addWidget(self.spec_button)
        listing.addWidget(heading)
        self.criterion = QLabel()
        self.criterion.setTextFormat(Qt.PlainText)
        self.criterion.setWordWrap(True)
        self.criterion.setMargin(7)
        self.criterion.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.criterion.setTextInteractionFlags(Qt.TextSelectableByMouse)
        listing.addWidget(self.criterion)
        self.table = RunList()
        self.table.tab_step.connect(self.switch_tab)
        table_setup(self.table)
        self.table.setWordWrap(False)
        self.table.setSortingEnabled(True)
        self.table.horizontalHeader().setSortIndicator(-1, Qt.AscendingOrder)
        self.table.horizontalHeader().setSortIndicatorClearable(True)
        self.proxy = QSortFilterProxyModel(self)
        self.proxy.setSortRole(Qt.UserRole)
        self.table.setModel(self.proxy)
        self.table.activated.connect(self.open_checks)
        self.table.selectionModel().currentRowChanged.connect(self.select_row)
        listing.addWidget(self.table)
        top.setMinimumHeight(130)
        self.middle.addWidget(top)

        lower, info = panel()
        self.tabs = QTabBar()
        self.tabs.setExpanding(False)
        self.tabs.setUsesScrollButtons(True)
        for text in ('측정 결과', '시험 조건', '관련 항목', '근거와 구현', '실행 이력'):
            self.tabs.addTab(text)
        info.addWidget(self.tabs)
        self.deck = QStackedWidget()
        self.detail = QTableWidget()
        self.fit = QTimer(self, singleShot=True, interval=80)
        self.fit.timeout.connect(self.detail.resizeRowsToContents)
        self.detail.horizontalHeader().sectionResized.connect(lambda: self.fit.start())
        table_setup(self.detail)
        self.detail.cellActivated.connect(self.follow)
        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.document().setDocumentMargin(12)
        self.deck.addWidget(self.detail)
        self.deck.addWidget(self.text)
        info.addWidget(self.deck, 1)
        self.files = QToolBar()
        self.files.setToolButtonStyle(Qt.ToolButtonTextOnly)
        info.addWidget(self.files)
        lower.setMinimumHeight(150)
        self.middle.addWidget(lower)
        self.middle.setMinimumWidth(350)
        self.split.addWidget(self.middle)

        right, inspector = panel()
        inspector.addWidget(title('선택 항목'))
        self.subject = QLabel()
        self.subject.setObjectName('subtitle')
        self.subject.setTextFormat(Qt.PlainText)
        self.subject.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.subject.setWordWrap(True)
        self.subject.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        inspector.addWidget(self.subject)
        self.inspector = QTableWidget()
        table_setup(self.inspector)
        self.inspector.horizontalHeader().hide()
        self.inspector.horizontalHeader().sectionResized.connect(self.inspector.resizeRowsToContents)
        self.inspector.setMinimumHeight(90)
        inspector.addWidget(self.inspector, 4)
        self.visual, viz = panel()
        self.plot_title = title('')
        viz.addWidget(self.plot_title)
        self.plot = Plot()
        viz.addWidget(self.plot, 1)
        self.legend = QLabel()
        self.legend.setAlignment(Qt.AlignCenter)
        self.legend.setWordWrap(True)
        self.legend.setObjectName('legend')
        viz.addWidget(self.legend)
        inspector.addWidget(self.visual, 6)
        right.setMinimumWidth(205)
        self.split.addWidget(right)
        self.split.setSizes([min(308, int(self.width()*.23)), int(self.width()*.62), min(340, int(self.width()*.24))])
        self.split.setStretchFactor(1, 1)
        self.middle.setSizes([290, 480])
        for key, widget in [('window', self), ('split', self.split), ('middle', self.middle)]:
            if saved := self.settings.value(key):
                if widget is self:
                    self.restoreGeometry(saved)
                else:
                    widget.restoreState(saved)
        selected_tab = self.settings.value('tab')
        self.tabs.setCurrentIndex(next((i for i in range(self.tabs.count()) if self.tabs.tabText(i) == selected_tab), 0))
        self.tabs.currentChanged.connect(self.show_detail)
        self.visual.hide()
        for sequence, slot in [('F5', self.refresh), ('Ctrl+F', self.focus_search), ('Alt+Left', self.go_back),
                               ('Ctrl+Tab', lambda: self.switch_tab(1)), ('Ctrl+Shift+Tab', lambda: self.switch_tab(-1)),
                               ('Ctrl+C', self.copy_rows)]:
            QShortcut(QKeySequence(sequence), self, activated=slot)
        self.refresh()

    def focus_search(self):
        self.search.setFocus()
        self.search.selectAll()

    def switch_tab(self, direction):
        visible = [i for i in range(self.tabs.count()) if self.tabs.isTabVisible(i)]
        if self.tabs.currentIndex() in visible:
            self.tabs.setCurrentIndex(visible[(visible.index(self.tabs.currentIndex())+direction) % len(visible)])

    def copy_rows(self):
        view = QApplication.focusWidget()
        if view in (self.table, self.detail, self.inspector):
            QApplication.clipboard().setText('\t'.join(str(c.data()) for c in view.selectedIndexes()))
        elif hasattr(view, 'copy'):
            view.copy()

    def changed(self, path):
        self.timer.start(350)

    def refresh(self):
        if self.closing:
            return
        self.timer.stop()
        if self.reader.isRunning():
            self.pending = True
            return
        self.state.setText('원본 조회 중…')
        self.reader.start()

    def finished(self):
        if self.closing:
            self.close()
            QApplication.instance().quit()
        elif self.pending:
            self.pending = False
            self.refresh()

    def failed(self, error):
        self.state.setText('갱신 보류 (재시도 중)')
        self.state.setToolTip(error)
        self.timer.start(3000)

    def loaded(self, views, paths):
        index = views.index
        if self.closing or self.pending:
            return
        watched = set(self.watcher.files()+self.watcher.directories())
        if watched - paths:
            self.watcher.removePaths(list(watched-paths))
        missed = self.watcher.addPaths(list(paths-watched)) if paths-watched else []
        self.state.setText(('일부 감시 보류' if missed else '자동 갱신')+'   '+datetime.now().strftime('%H:%M:%S'))
        self.state.setToolTip('\n'.join(missed) if missed else '코드, 시나리오, 결과 파일 변경을 감시합니다.')
        first = self.index is None
        self.views = views
        self.index = index
        if self.pin:
            self.pin = index.rows.get(self.pin.key) or index.timeline.get(self.pin.key)
        self.populate_tree()
        self.show_view(keep=True)
        if first and not self.search.hasFocus():
            self.table.setFocus()

    def event(self, event):
        if event.type() == QEvent.WindowActivate and getattr(self, 'index', None):
            self.timer.start(250)
        return super().event(event)

    def closeEvent(self, event):
        self.closing = True
        self.timer.stop()
        if self.reader.isRunning():
            event.ignore()
            self.hide()
            return
        self.settings.setValue('window', self.saveGeometry())
        self.settings.setValue('split', self.split.saveState())
        self.settings.setValue('middle', self.middle.saveState())
        self.settings.setValue('tab', self.tabs.tabText(self.tabs.currentIndex()))
        self.settings.setValue('view', self.view)
        self.settings.setValue('key', self.selected)
        super().closeEvent(event)

    def populate_tree(self):
        index = self.index
        y = self.tree.verticalScrollBar().value()
        expanded = {key: node.isExpanded() for key, node in getattr(self,'nodes',{}).items()}
        with QSignalBlocker(self.tree):
            self.tree.clear()
            self.nodes = {}
            self.lists = self.views.lists
            self.roles, self.scopes = self.views.roles, self.views.scopes
            self.req_views, self.check_columns = self.views.req_views, self.views.check_columns
            for key, (parent, label, opened) in self.views.tree.items():
                it = QTreeWidgetItem(self.nodes[parent] if parent else self.tree, [label])
                self.nodes[key] = it
                it.setData(0, Qt.UserRole, key)
                it.setToolTip(0, f'{label} ({len(self.lists[key])}개)')
                if not parent:
                    it.setExpanded(opened)
                    font = it.font(0)
                    font.setBold(True)
                    it.setFont(0, font)
                    it.setBackground(0, QColor("#e9edef"))
            for key, state in expanded.items():
                if key in self.nodes:
                    self.nodes[key].setExpanded(state)
            if self.view not in self.nodes:
                self.view, self.selected = '요구사항', ''
            if expanded:
                self.tree.setCurrentItem(self.nodes[self.view])
                self.tree.verticalScrollBar().setValue(y)
            else:
                self.select_node(self.view)

    def select_node(self, key):
        item = self.nodes[key]
        parent = item.parent()
        while parent:
            parent.setExpanded(True)
            parent = parent.parent()
        self.tree.setCurrentItem(item)
        self.tree.scrollToItem(item)

    def open_checks(self, cell):
        if self.row and self.row.group == '요구사항' and self.view != '요구사항':
            self.back_stack.append((self.view, self.selected, self.search.text(), self.filter.currentData()))
            self.back.setEnabled(True)
            self.navigate('요구사항', self.row.key)
            return
        if self.view != '요구사항' or not self.row:
            return
        key = self.req_views.get(self.row.key)
        if key:
            self.back_stack.append((self.view, self.selected, self.search.text(), self.filter.currentData()))
            self.back.setEnabled(True)
            level = self.check_columns[cell.column()-1] if 1 <= cell.column() <= len(self.check_columns) else ''
            self.navigate(key, result=level if level in self.roles[key].values() else '')

    def match_series(self, checked):
        self.series = self.row.series if checked and self.row else ()
        self.filter_rows()

    def open_spec(self):
        reqs = self.scopes.get(self.view, [])
        if reqs:
            self.back_stack.append((self.view, self.selected, self.search.text(), self.filter.currentData()))
            self.back.setEnabled(True)
            self.navigate('요구사항', reqs[0].key)

    def select_view(self, node, old):
        if node and (key := node.data(0, Qt.UserRole)):
            self.navigate(key)

    def navigate(self, key, target='', query='', result=''):
        self.view, self.selected = key, target
        with QSignalBlocker(self.tree), QSignalBlocker(self.search):
            self.select_node(key)
            self.search.setText(query)
        self.show_view(result=result)

    def show_view(self, keep=False, result=''):
        entries = self.lists[self.view]
        self.same.setVisible(self.view == '이력')
        if not keep:
            self.same.setChecked(False)
            self.series = ()
        reqs = self.scopes.get(self.view, [])
        single = len(reqs) == 1
        self.spec_button.setVisible(single)
        self.criterion.setVisible(single)
        if single:
            req = reqs[0]
            self.criterion.setText(req.item['text'] + ('\n' + req.note if req.note else ''))
        if keep:
            result = self.filter.currentData()
        with QSignalBlocker(self.filter):
            self.filter.clear()
            if self.view == '전체':
                self.filter.addItem('모든 기능', '')
                for tag in sorted(self.index.features):
                    self.filter.addItem(tag, tag)
                self.filter.setVisible(True)
                self.filter.setCurrentIndex(max(self.filter.findData(result), 0))
            else:
                self.populate_filter(entries, result)
        self.filter_rows(keep=keep)

    def populate_filter(self, entries, result):
        if self.view in self.scopes:
            roles = self.roles[self.view]
            self.filter.addItem('모든 구분', '')
            present = set(roles.values())
            for role in catalog.LEVELS:
                if self.view == '기능' or role in present:
                    count = sum(v == role for v in roles.values())
                    self.filter.addItem(f'{role} ({count})', role)
            for role in sorted(present.difference(catalog.LEVELS)):
                self.filter.addItem(role, role)
            self.filter.setVisible(self.filter.count() > 2)
            self.filter.setCurrentIndex(max(self.filter.findData(result), 0))
            return
        categorized = self.view in ('추적표', '분류/테스트 소스 후보')
        if self.view == '요구사항':
            self.filter.addItem('모든 요구사항', '')
            self.filter.addItem('실패한 시험 있음', '실패')
            self.filter.addItem('검증 방법 없음', '검증 방법 없음')
            self.filter.addItem('공식 평가 전용', '공식 평가 전용')
            self.filter.addItem('시험 연결됨', '시험 연결됨')
            self.filter.setCurrentIndex(max(self.filter.findData(result),0))
            self.filter.show()
            return
        self.filter.addItem('모든 구분' if categorized else '모든 상태', '')
        choices = {self.views.filter_value(self.view, r) for r in entries} - {''}
        self.filter.setVisible(len(choices) > 1 or bool(result))
        for value in sorted(choices | ({result} if result else set())):
            self.filter.addItem(value, value)
        self.filter.setCurrentIndex(max(self.filter.findData(result), 0))

    def filter_rows(self, *args, keep=False):
        if self.index is None:
            return
        rows = self.views.select(self.view, self.search.text(), self.filter.currentData(), self.series)
        label = self.nodes[self.view].text(0)
        if self.view == '요구사항':
            label = f'기능 {sum(len(path)==1 for path in self.index.branches)}개   /   요구사항 {len(rows)}건'
        else:
            label += f'    /    {len(rows)}'
        self.path.setText('  '+label)
        self.path.setToolTip(label)
        headers, values = self.views.table(self.view, rows)
        previous = self.proxy.sourceModel()
        header = self.table.horizontalHeader()
        if previous:
            self.widths[tuple(previous.headers)] = header.saveState()
        x, y = self.table.horizontalScrollBar().value(), self.table.verticalScrollBar().value()
        model_type = RequirementTable if self.view == '요구사항' else Table
        model = model_type(rows, headers, values, self)
        with QSignalBlocker(self.table.selectionModel()):
            self.proxy.setSourceModel(model)
            if previous:
                previous.deleteLater()
            if saved := self.widths.get(tuple(headers)):
                header.restoreState(saved)
            else:
                header.setSortIndicator(-1, Qt.AscendingOrder)
                header.setSectionResizeMode(QHeaderView.Interactive)
                header.setMinimumSectionSize(40 if self.view == '요구사항' else -1)
                self.table.resizeColumnsToContents()
                for c in range(1, len(headers)):
                    width = min(224, self.table.columnWidth(c)+4)
                    if self.view == '요구사항':
                        width = header.fontMetrics().horizontalAdvance(headers[c]) + 30
                    self.table.setColumnWidth(c, width)
            self.table.fit_title()
            self.proxy.sort(header.sortIndicatorSection(), header.sortIndicatorOrder())
            idx = next((i for i, r in enumerate(rows) if r.key == self.selected), None)
            if idx is None and rows and (not self.selected or not keep):
                idx = self.proxy.mapToSource(self.proxy.index(0, 0)).row()
            if idx is not None:
                current = self.proxy.mapFromSource(model.index(idx, 0))
                self.table.setCurrentIndex(current)
                if not keep:
                    self.table.scrollTo(current)
                self.selected = rows[idx].key
            else:
                self.table.clearSelection()
            if keep and previous:
                self.table.horizontalScrollBar().setValue(x)
                self.table.verticalScrollBar().setValue(y)
        self.display(rows[idx] if idx is not None else None, keep=keep)

    def select_row(self, current, old):
        if current.isValid():
            idx = self.proxy.mapToSource(current).row()
            self.display(self.proxy.sourceModel().rows[idx])

    def display(self, row, keep=False):
        self.row = row
        self.same.setEnabled(bool(row or self.series))
        self.observe.setVisible(bool(row and row.observation))
        self.copy_button.setEnabled(bool(row and row.measurements))
        self.pin_button.setEnabled(bool(self.pin or (row and row.measurements)))
        self.pin_button.setText('기준 해제' if self.pin else '비교 기준 고정')
        self.pin_text.setText('기준   '+self.pin.caption if self.pin else '')
        if self.pin and self.pin.started:
            self.pin_text.setText('기준   '+self.pin.started)
        self.pin_text.setToolTip(self.pin_text.text())
        if not row:
            self.visual.hide()
            self.subject.clear()
            self.inspector.setRowCount(0)
            self.show_detail()
            return
        self.selected = row.key
        self.subject.setText(row.caption)
        links = list(self.index.links(row))
        props = self.views.properties(row)
        self.inspector.setVisible(bool(props))
        scroll = self.inspector.verticalScrollBar()
        y = scroll.value()
        populate(self.inspector, ['항목','값'], list(props.items()), stretch=1)
        scroll.setValue(y if keep else 0)
        history = self.index.history.get(row.key, [])
        enabled = (bool(row.measurements), bool(row.conditions), bool(links),
                   (bool(row.item['text']) and row.group != '요구사항') or row.group == '테스트 소스 후보', bool(history))
        with QSignalBlocker(self.tabs):
            tab = self.tabs.currentIndex()
            for i, available in enumerate(enabled):
                self.tabs.setTabVisible(i, available)
            if tab < 0 or not enabled[tab]:
                tab = next((i for i in (0, 4, 1, 2, 3) if enabled[i]), -1)
            self.tabs.setCurrentIndex(tab)
        self.tabs.setVisible(any(enabled))
        self.visual.setVisible(bool(row.plot))
        self.plot.chart = row.plot
        if row.plot:
            self.plot_title.setText(row.plot.title)
            self.legend.setText(row.plot.legend+'<br>'+row.plot.caption)
            self.plot.update()
        self.show_detail(keep=keep)

    def pin_row(self):
        self.pin = None if self.pin else self.row
        self.display(self.row)

    def reference(self):
        return self.pin if workspace.compatible(self.row, self.pin) else None

    def observe_run(self):
        from PySide6.QtCore import QProcess
        run = self.row.observation
        root = catalog.ROOT
        python = root/'apps/learn/.venv-cuda/Scripts/python.exe'
        for path in (python, root/'apps/sim/build/sim_city.exe', root/'apps/sim/viewer/figure.exe', root/run['model']):
            if not path.is_file():
                QMessageBox.warning(self, '실행 파일 확인', str(path))
                return
        folder = catalog.SIM_OUT/'observations'/uuid4().hex
        try:
            folder.mkdir(parents=True)
            plan = folder/'plan.json'
            plan.write_text(json.dumps({'runs':[run]}, ensure_ascii=False, indent=2), encoding='utf8')
            viewer = QProcess()
            viewer.setWorkingDirectory(str(root))
            viewer.setProgram(str(python))
            viewer.setArguments(['-E','apps/sim/python/closed_loop.py','run','--plan',str(plan),
                                 '--jobs','1','--view','gui','--out',str(folder)])
            viewer.setStandardOutputFile(str(folder/'launch.log'))
            viewer.setProcessChannelMode(QProcess.MergedChannels)
            ok, _ = viewer.startDetached()
            if not ok:
                raise OSError(viewer.errorString())
            self.state.setText('시뮬레이션 시작')
            self.state.setToolTip(str(folder))
        except OSError as error:
            QMessageBox.warning(self, '시뮬레이션 실행 오류', str(error))

    def copy_observation(self):
        row = self.row
        ref = self.reference()
        lines = [f'## {PROJECT} / {row.group}', '']
        for title, record in [('기준', ref), ('선택', row)]:
            if not record:
                continue
            lines.append(f"### {title} / {record.caption} ({record.status})")
            lines.append('')
            for label, value, unit in record.measurements:
                if value not in ('', None):
                    lines.append(f'- {label}  {value} {unit}'.rstrip())
            lines.append('')
            if record.started:
                lines.append(f'- 기록 시각  {record.started}')
                if version := record.conditions.get('소스 버전'):
                    lines.append(f'- 소스 버전  {version}')
            for label, path in record.files.items():
                if path.is_file():
                    lines.append(f'- {label}  `{path.relative_to(catalog.ROOT).as_posix()}`')
            lines.append('')
        if ref:
            changes = [f"- {k}  {ref.conditions.get(k, '—')} → {row.conditions.get(k, '—')}"
                       for k in ref.conditions | row.conditions if ref.conditions.get(k) != row.conditions.get(k)]
            if changes:
                lines.extend(['### 입력 조건 차이', '', *changes])
        QApplication.clipboard().setText('\n'.join(lines))

    def show_detail(self, *args, keep=False):
        r = self.row
        tab = self.tabs.currentIndex()
        self.targets = []
        for action in self.files.actions():
            action.deleteLater()
        self.files.clear()
        self.files.hide()
        scroll = self.deck.currentWidget().verticalScrollBar()
        y = scroll.value()
        def table(headers, rows, numeric=(), stretch=0):
            self.deck.setCurrentWidget(self.detail)
            if tab == 0:
                shown = [[METRIC_LABELS.get(name, name), *values] for name, *values in rows]
                populate(self.detail, headers, shown, numeric, stretch)
                for i, (name, *_) in enumerate(rows):
                    self.detail.item(i, 0).setToolTip(name)
            else:
                populate(self.detail, headers, rows, numeric, stretch)

        def plain(body):
            self.deck.setCurrentWidget(self.text)
            self.text.setPlainText(body)

        if not r:
            self.tabs.hide()
            if self.view in self.scopes and not self.lists[self.view]:
                plain('연결된 시험 없음')
            else:
                plain('선택 항목이 현재 목록에 없습니다.' if self.selected else '해당 항목 없음')
            return
        files = dict(r.files)
        if tab == 4:
            for _, path, *_ in self.index.history[r.key]:
                files[path.name] = path
        for title, path in files.items():
            if path.is_file():
                action = self.files.addAction(title)
                action.setToolTip(str(path))
                action.triggered.connect(lambda checked=False, p=path: open_file(p))
        self.files.setVisible(bool(self.files.actions()))
        ref = self.reference()
        if tab == 0 and r.measurements:
            if ref:
                rows = workspace.differences(ref, r)
                table(['항목','기준','선택','차이','단위'], rows, (1,2,3), -1)
            else:
                table(['항목','기록값','단위'], r.measurements, (1,), -1)
        elif tab == 1:
            if ref:
                table(['입력 항목','기준','선택','비교'], workspace.conditions(ref,r), (), 2)
            else:
                table(['입력 항목','조건 및 출처'], list(r.conditions.items()), (), 1)
        elif tab == 2:
            edges = sorted(self.index.links(r), key=lambda edge: edge[2])
            self.targets = [target for _, target, _ in edges]
            table(['관계','항목','상태'], [(role,t.caption,t.status) for role,t,_ in edges], (), 1)
        elif tab == 4:
            plain('\n\n'.join(f"{stamp[:19]}   {self.index.outcome(r.item, status)}   {path.name}\n{log or ''}".strip()
                               for stamp,path,status,log,*_ in self.index.history[r.key]))
        else:
            plain(workspace.source(r))
        self.deck.currentWidget().verticalScrollBar().setValue(y if keep else 0)

    def follow(self, i, column):
        if i >= len(self.targets):
            return
        target = self.targets[i]
        self.back_stack.append((self.view, self.selected, self.search.text(), self.filter.currentData()))
        self.back.setEnabled(True)
        if target.group == '주행 시나리오':
            key = '시나리오'
        elif target.group == '요구사항':
            key = '요구사항'
        else:
            key = '추적표' if target.group in TRACE_GROUPS else '분류/'+target.group
        self.navigate(key, target.key)
        self.table.setFocus()

    def go_back(self):
        if self.back_stack:
            key, target, search, result = self.back_stack.pop()
            self.navigate(key if key in self.nodes else '전체', target, search, result)
            self.back.setEnabled(bool(self.back_stack))


STYLE = """
QWidget {background:#ffffff; color:#212b30; font-family:"Malgun Gothic"; font-size:13px}
QWidget#bar, QWidget#strip, QLabel#section, QLabel#path, QLabel#brand, QHeaderView::section {
    background:#f3f5f6}
QWidget#bar QLabel {background:transparent}
QWidget#bar {border-bottom:1px solid #bec6ca}
QLabel#brand {font-size:16px;font-weight:bold}
QLabel#section, QLabel#path {font-weight:bold;padding:7px 9px}
QLabel#section {border-bottom:1px solid #ced5d8}
QLabel#subtitle {font-weight:bold;font-size:14px;padding:8px 12px}
QLabel#legend {color:#435660;padding:7px 12px}
QPushButton, QComboBox {padding:4px 10px;border:1px solid #c6cccf;border-radius:2px}
QPushButton:hover, QComboBox:hover {background:#e7eeed}
QPushButton:disabled {color:#899398}
QLineEdit {margin:7px;padding:6px;border:1px solid #cbd3d7}
QLineEdit:focus {border-color:#10705e}
QToolBar {border:0;border-top:1px solid #ced5d8;spacing:5px}
QToolButton {color:#126555;padding:5px}
QToolButton:hover {background:#e7eeed}
QTreeView, QTableView, QPlainTextEdit {border:none;alternate-background-color:#f8fafb;
   selection-background-color:#d9ebe6;selection-color:#113f35}
QTreeView::item {height:29px;padding-left:3px}
QTableView::item {padding:0 6px;border-bottom:1px solid #e1e6e8}
QTableView::item:selected, QTreeView::item:selected {background:#d9ebe6;color:#113f35}
QHeaderView::section {border:0;border-bottom:1px solid #cdd4d7;border-right:1px solid #dce1e4;
  padding:6px 7px;color:#40515c;text-align:left}
QTabBar::tab {background:#f3f5f6;border-bottom:2px solid #ced5d8;padding:9px 14px}
QTabBar::tab:selected {background:white;color:#006852;border-bottom:3px solid #006852;font-weight:bold}
QSplitter::handle {background:#c9d1d4;width:4px;height:4px}
QSplitter::handle:hover {background:#719c94}
"""


def create_app():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    app.setStyleSheet(STYLE)
    return app


if __name__ == '__main__':
    app = create_app()
    window = Workbench()
    window.show()
    sys.exit(app.exec())

