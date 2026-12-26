"""Live TrajectoryModel observations. Creating the tab only reads development plans."""

import json
from pathlib import Path
import secrets
import zlib
import sys

from PySide6.QtCore import QProcess, QProcessEnvironment, Qt, QTimer
from PySide6.QtGui import QPainter, QColor, QShortcut
from PySide6.QtWidgets import (
    QCheckBox,
    QSlider,
    QSpinBox,
    QInputDialog,
    QTableWidget,
    QTableWidgetItem,
    QComboBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)
import win32api
import win32con
import win32job

from development import development, new_observation, read_plan

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'apps/sim'))
from viewer.canvas import Canvas, INK, LAYERS, reason  # noqa: E402
from viewer.replay import Recording, EVENTS, COLORS  # noqa: E402


def own_process(pid, name):
    job = win32job.CreateJobObject(None, name)
    kind = win32job.JobObjectExtendedLimitInformation
    info = win32job.QueryInformationJobObject(job, kind)
    info['BasicLimitInformation']['LimitFlags'] = win32job.JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
    win32job.SetInformationJobObject(job, kind, info)
    process = win32api.OpenProcess(win32con.PROCESS_SET_QUOTA | win32con.PROCESS_TERMINATE, False, pid)
    try:
        win32job.AssignProcessToJobObject(job, process)
    finally:
        process.Close()
    return job


class Marks(QWidget):
    def __init__(self):
        super().__init__()
        self.events = {}
        self.last = 1
        self.setFixedHeight(18)

    def paintEvent(self, event):
        with QPainter(self) as p:
            p.fillRect(self.rect(), QColor('#e8edf4'))
            for i, kinds in self.events.items():
                x = 7 + round((self.width() - 14) * i / max(1, self.last))
                for j, k in enumerate(kinds):
                    p.fillRect(x - 1, 18 * j // len(kinds), 3, 18 // len(kinds) + 1, QColor(COLORS[k]))


class Observation(QWidget):
    def __init__(self):
        super().__init__()
        self.job = self.record = None
        self.running = self.paused = self.busy = self.split = self.live = False
        self.queue = []
        self.process = QProcess(self)
        self.process.setWorkingDirectory(str(ROOT))
        env = QProcessEnvironment.systemEnvironment()
        for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'PYTHONUTF8'):
            env.insert(key, '1')
        self.process.setProcessEnvironment(env)
        self.process.readyReadStandardOutput.connect(self.progress)
        self.process.finished.connect(self.exited)
        self.timer = QTimer(self, timerType=Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.canvas = Canvas()
        self.canvas.clicked.connect(self.focus)
        self.canvas.setMinimumSize(340, 220)
        self.scenes = QComboBox()
        self.model = QComboBox()
        self.model.addItem('계획 기본 모델')
        self.grid = QComboBox()
        for size, label in [(1, '1 × 1'), (4, '2 × 2'), (8, '2 × 4')]:
            self.grid.addItem(label, size)
        self.page = QComboBox()
        self.page.hide()
        self.grid.currentIndexChanged.connect(self.layout_slots)
        self.page.currentIndexChanged.connect(self.show_page)
        self.speed = QComboBox()
        for speed in (0.25, 0.5, 1, 2, 4, 0):
            self.speed.addItem(f'{speed:g}×' if speed else '최대 속도', speed)
        self.speed.setCurrentIndex(2)
        self.speed.currentIndexChanged.connect(self.rate)
        self.play = QPushButton('재생', clicked=self.start)
        self.pause = QPushButton('일시정지', clicked=self.toggle)
        self.stop = QPushButton('중지', clicked=self.shutdown)
        self.next = QPushButton('다음 장면', clicked=self.advance)
        self.png = QPushButton('PNG', clicked=self.save)
        self.back = QPushButton('격자로  Esc', clicked=lambda: self.focus(-1))
        self.state = QLabel('개발용 계획을 재생하거나 저장된 주행을 여세요.')
        self.state.setTextFormat(Qt.PlainText)
        self.state.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        layout = QVBoxLayout(self)

        def bar(*widgets):
            row = QHBoxLayout()
            layout.addLayout(row)
            for w in widgets:
                row.addWidget(w, 1 if w in (self.scenes, self.model) else 0)

        bar(
            self.scenes,
            self.model,
            QPushButton('모델…', clicked=self.choose_model),
            self.grid,
            self.page,
            QPushButton('기록 열기…', clicked=self.choose_record),
            self.png,
        )
        for widget in (self.scenes, self.model):
            widget.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.layers = [QCheckBox(name) for name in LAYERS]
        for layer in self.layers:
            layer.setChecked(True)
            layer.toggled.connect(self.layers_changed)
        bar(*self.layers, self.back)
        panel = QHBoxLayout()
        layout.addLayout(panel, 1)
        panel.addWidget(self.canvas, 1)
        self.table = QTableWidget(16, 3)
        self.table.setHorizontalHeaderLabels(['후보', '점수', '탈락 사유'])
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(22)
        self.table.setFixedWidth(265)
        self.table.setColumnWidth(0, 81)
        self.table.setColumnWidth(1, 70)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        for i in range(16):
            for j in range(3):
                self.table.setItem(i, j, QTableWidgetItem())
        self.table.cellClicked.connect(lambda i, j: self.k.setValue(i))
        panel.addWidget(self.table)
        self.detail = QLabel()
        self.detail.setTextFormat(Qt.PlainText)
        self.detail.setToolTip(
            "선택 경로는 청록색, 비교할 후보는 점선입니다. 여러 탈락 사유가 겹치면 접촉·도로·신호·속도 순으로 색을 정합니다."
        )
        self.detail.setWordWrap(True)
        layout.addWidget(self.detail)
        self.diff = QLabel()
        self.diff.setWordWrap(True)
        layout.addWidget(self.diff)
        self.marks = Marks()
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 0)
        self.slider.sliderPressed.connect(self.freeze)
        self.slider.valueChanged.connect(self.display)
        layout.addWidget(self.marks)
        layout.addWidget(self.slider)
        self.filter = QComboBox()
        self.filter.addItem('모든 이벤트')
        for label, color in zip(EVENTS, COLORS):
            self.filter.addItem(label)
            self.filter.setItemData(self.filter.count() - 1, QColor(color), Qt.ForegroundRole)
        self.filter.currentIndexChanged.connect(self.reindex)
        self.clock = QLabel('0.0 s')
        bar(
            self.play,
            self.pause,
            self.stop,
            self.next,
            self.speed,
            self.clock,
            QPushButton('←', clicked=lambda: self.step(-1)),
            QPushButton('→', clicked=lambda: self.step(1)),
            self.filter,
            QPushButton('이전 이벤트', clicked=lambda: self.jump(-1)),
            QPushButton('다음 이벤트', clicked=lambda: self.jump(1)),
        )
        self.kind = QComboBox()
        self.kind.addItem('선택 vs 후보 · 첫 1초', 'candidate')
        self.kind.addItem('신경망 단독 vs 안전 제한', 'modes')
        self.k = QSpinBox()
        self.k.setRange(0, 15)
        self.k.valueChanged.connect(self.inspect)
        self.compare = QPushButton('분기 비교 A / B', clicked=self.branch)
        self.compare.setToolTip("라이브 화면에서 타일을 확대하고 최신 프레임에 일시정지하세요.")
        self.resume = QPushButton('원본 복귀', clicked=self.restore)
        bar(self.kind, QLabel('후보'), self.k, self.compare, self.resume, self.state)
        for key, fn in [
            ('Space', self.toggle),
            ('Left', lambda: self.step(-1)),
            ('Right', lambda: self.step(1)),
            ('Esc', lambda: self.focus(-1)),
        ]:
            QShortcut(key, self, context=Qt.WidgetWithChildrenShortcut, activated=fn)
        for plan in sorted((ROOT / 'apps/sim/scenarios').glob('*.json')):
            try:
                runs = read_plan(plan)['runs']
            except (OSError, ValueError, KeyError):
                continue
            if all(r.get('policy') == 'neural' for r in runs):
                self.scenes.addItem(f'{plan.stem} · 전체 {len(runs)}장면', runs)
                for run in runs:
                    self.scenes.addItem(f'{plan.stem} · {run.get("case") or run["name"]}', [run])
        self.controls()

    def controls(self):
        self.play.setEnabled(not self.running)
        self.grid.setEnabled(not self.running or bool(self.canvas.frame and len(self.canvas.frame) > 2))
        self.pause.setEnabled(self.running)
        self.pause.setText('계속' if self.paused else '일시정지')
        self.stop.setEnabled(bool(self.job or self.running))
        self.next.setEnabled(bool(self.queue) and not self.busy)
        self.resume.setEnabled(bool(self.job and self.split and not self.busy))
        self.png.setEnabled(bool(self.canvas.frame))
        self.back.setEnabled(self.canvas.focus >= 0)
        self.compare.setEnabled(
            bool(
                self.live
                and not self.busy
                and not self.split
                and self.paused
                and self.record
                and self.slider.value() == self.slider.maximum()
                and self.canvas.frame
                and (self.canvas.focus >= 0 or len(self.canvas.frame) == 1)
                and not self.canvas.frame[max(0, self.canvas.focus)].get('end')
            )
        )

    def layers_changed(self):
        self.canvas.layers = [w.text() for w in self.layers if w.isChecked()]
        self.canvas.update()

    def choose_model(self):
        model, _ = QFileDialog.getOpenFileName(self, '개발용 신경망 모델', str(ROOT / 'apps/learn/runs'), '*.pt')
        if model:
            if self.model.findData(model) < 0:
                self.model.addItem('/'.join(Path(model).parts[-4:]), model)
            self.model.setCurrentIndex(self.model.findData(model))

    def observe(self, run):
        if self.running:
            self.state.setText('먼저 재생을 중지하세요.')
            return
        for i in range(self.scenes.count()):
            if self.scenes.itemData(i) == [run]:
                self.scenes.setCurrentIndex(i)
                break
        else:
            self.scenes.addItem(run['name'], [run])
            self.scenes.setCurrentIndex(self.scenes.count() - 1)
        self.start()

    def choose_record(self):
        file, _ = QFileDialog.getOpenFileName(
            self,
            '주행 기록',
            str(ROOT / 'apps/sim/out'),
            '주행 기록 (*.b3 metrics.json episode.jsonl episode.jsonl.gz summary.json)',
        )
        if file:
            try:
                path = Path(file).resolve()
                if path.name == 'summary.json' and development(path):
                    names = [r['name'] for r in read_plan(path.parent / 'plan.json')['runs']]
                    name, ok = QInputDialog.getItem(self, '주행 선택', '장면', names, editable=False)
                    if not ok:
                        return
                    path = path.parent / name / 'metrics.json'
                self.load(path)
            except (ValueError, OSError, KeyError, IndexError, TypeError, zlib.error) as e:
                self.state.setText(str(e))

    def load(self, path):
        path = Path(path).resolve()
        if not development(path):
            raise ValueError('개발 기록만 열 수 있습니다.')
        self.shutdown()
        self.folder = path.parent
        self.set_record(Recording(path))
        self.paused = self.running = True
        self.state.setText(path.name)
        self.state.setToolTip(str(path))
        self.controls()

    def set_record(self, r):
        self.record = r
        self.canvas.frame = None
        self.canvas.visible = slice(None)
        self.page.hide()
        self.canvas.focus = -1
        self.slider.blockSignals(True)
        self.slider.setRange(0, max(0, len(r.index) - 1))
        self.slider.setValue(0)
        self.slider.blockSignals(False)
        self.reindex()
        if r.index:
            self.display(0)

    def start(self):
        if self.running:
            self.toggle()
            return
        self.shutdown()
        self.width = self.grid.currentData()
        runs = [dict(r, model=self.model.currentData() or r.get('model')) for r in self.scenes.currentData()]
        if not development(runs) or any(not (ROOT / (r['model'] or '')).is_file() for r in runs):
            self.state.setText('개발용 모델과 주행 계획을 확인하세요.')
            return
        if self.width > 1 and len(runs) == 1:
            for j in range(1, self.width):
                r = runs[0]
                args = list(r['args'])
                seed = r['seed'] + j
                args[args.index('--seed') + 1] = str(seed)
                runs.append(dict(r, name=f"{r['name']} · {seed}", seed=seed, args=args))
        self.queue = [runs[i : i + self.width] for i in range(0, len(runs), self.width)]
        self.process.start(
            str(ROOT / 'apps/learn/.venv-cuda/Scripts/python.exe'),
            ['-E', '-X', 'utf8', '-u', 'apps/sim/python/observation.py'],
        )
        try:
            if not self.process.waitForStarted():
                raise OSError(self.process.errorString())
            self.job = own_process(self.process.processId(), secrets.token_hex(16))
            self.advance()
        except (OSError, win32api.error) as e:
            self.shutdown()
            self.state.setText(str(e))

    def send(self, **cmd):
        self.busy = True
        self.process.write((json.dumps(cmd) + '\n').encode())
        self.controls()

    def advance(self):
        if not self.queue or self.busy:
            return
        plan = new_observation(self.queue.pop(0))
        self.folder = plan.parent
        self.record = self.canvas.frame = None
        self.canvas.focus = -1
        self.canvas.visible = slice(None)
        self.page.hide()
        self.canvas.update()
        self.running = self.live = True
        self.paused = self.split = False
        self.state.setText('준비 중 · ' + str(self.folder))
        self.send(plan=str(plan), width=self.width)
        self.rate()

    def branch(self):
        if not self.compare.isEnabled():
            return
        self.parent_record = self.record, self.canvas.focus
        self.split = True
        self.send(source=max(0, self.canvas.focus), kind=self.kind.currentData(), k=self.k.value())

    def restore(self):
        self.freeze()
        self.send(resume=True)

    def progress(self):
        while self.process.canReadLine():
            data = json.loads(bytes(self.process.readLine()))
            self.busy = False
            if data.get('resumed'):
                self.split = False
                self.live = self.running = self.paused = True
                record, focus = self.parent_record
                self.set_record(record)
                self.slider.setValue(self.slider.maximum())
                self.focus(focus)
                self.parent_record = None
                self.state.setText('원본의 분기 시점으로 돌아왔습니다.')
                continue
            path = Path(data['path'])
            if not self.record or self.record.path != path:
                self.set_record(Recording(path, live=True))
            index = self.record.index
            index.append(data['index'])
            n = len(index) - 1
            self.slider.setMaximum(n)
            self.mark(n)
            self.marks.update()
            if not self.paused or not n or self.slider.value() == n - 1:
                self.slider.setValue(n)
                if not n:
                    self.display(n)
            self.state.setText(
                f"복제 {data['copy_ms']:.4f} ms" if self.split else path.parent.name + ' / ' + path.name
            )
            self.state.setToolTip(str(path))
            if data['done']:
                self.live = self.running = False
                self.timer.stop()
                if self.queue and not self.split:
                    self.advance()
            self.controls()

    def layout_slots(self):
        if not self.canvas.frame:
            return
        count = len(self.canvas.frame)
        if count < 3:
            return
        size = self.grid.currentData()
        self.page.blockSignals(True)
        self.page.clear()
        for start in range(0, count, size):
            label = str(start + 1) if size == 1 else f'{start + 1}–{min(count, start + size)}'
            self.page.addItem('슬롯 ' + label, start)
        self.page.blockSignals(False)
        self.page.setVisible(count > size)
        self.show_page()

    def show_page(self):
        start = self.page.currentData() or 0
        size = self.grid.currentData()
        self.canvas.visible = slice(start, start + size)
        self.focus(start if size == 1 else -1)

    def focus(self, i):
        if i < 0 and self.canvas.frame and self.canvas.visible.stop == 1 + (self.canvas.visible.start or 0):
            self.grid.setCurrentIndex(2 if len(self.canvas.frame) > 4 else 1)
            return
        self.canvas.focus = i
        self.reindex()
        self.canvas.update()
        self.inspect()
        self.controls()

    def mark(self, i):
        self.marks.last = i
        rows = self.record.index[i][2]
        if self.canvas.focus >= 0:
            rows = [rows[self.canvas.focus]]
        else:
            rows = rows[self.canvas.visible]
        kinds = sorted({k for row in rows for k in row if self.filter.currentIndex() in (0, k + 1)})
        if kinds:
            self.marks.events[i] = kinds

    def reindex(self):
        self.marks.events.clear()
        if self.record:
            for i in range(len(self.record.index)):
                self.mark(i)
        self.marks.update()

    def display(self, i):
        if not self.record or not self.record.index:
            return
        rows = self.record.read(i)
        first = self.canvas.frame is None
        self.canvas.frame = rows
        if first:
            self.grid.blockSignals(True)
            self.grid.setCurrentIndex(2 if len(rows) > 4 else 1 if len(rows) > 1 else 0)
            self.grid.blockSignals(False)
            if len(rows) > 2:
                self.layout_slots()
        self.canvas.update()
        self.clock.setText(f"{self.record.index[i][3]:.2f} s")
        self.diff.clear()
        if len(rows) == 2 and rows[0]['name'].startswith('A ·'):
            a, b = rows
            if abs(a['t'] - b['t']) < 0.001:
                fields = [
                    ('v', '속도'),
                    ('a', '가속'),
                    ('jerk', '저크'),
                    ('edge', '경계'),
                    ('collisions', '충돌'),
                    ('red', '적색'),
                    ('distance', '거리'),
                ]
                self.diff.setText(
                    'A / B (B-A)    '
                    + '    '.join(
                        f"{label} {a[k]:.2f}/{b[k]:.2f} ({b[k] - a[k]:+.2f})"
                        for k, label in fields
                        if k in a and k in b
                    )
                )
            else:
                self.diff.setText('한 분기가 먼저 종료되어 동시각 비교를 마쳤습니다.')
        self.inspect()
        self.controls()

    def inspect(self):
        rows = self.canvas.frame
        if not rows:
            return
        show = len(rows) == 1 or self.canvas.focus >= 0
        self.table.setVisible(show)
        self.detail.setVisible(show)
        if not show:
            self.canvas.highlight = -1
            return
        f = rows[max(0, self.canvas.focus)]
        k = self.k.value()
        self.canvas.highlight = k
        self.canvas.update()
        scores, masks = f.get('scores') or [], f.get('masks') or []
        self.table.setVisible(bool(scores or masks))
        for i in range(16):
            mask = masks[i] if i < len(masks) else 0
            color = INK[(mask & -mask).bit_length() - 1] if mask else '#007562'
            self.table.item(i, 2).setForeground(QColor(color))
            chosen = i == f.get('choice')
            values = [
                str(i) + (' 선택' if chosen else ''),
                f'{scores[i]:.4f}' if i < len(scores) else '—',
                reason(masks[i]) if i < len(masks) else '—',
            ]
            for j, v in enumerate(values):
                cell = self.table.item(i, j)
                cell.setText(v)
                cell.setBackground(QColor('#d3f4ea') if chosen else Qt.transparent)
                cell.setToolTip(v)
        heads = f['heads'][k] if 'heads' in f else f.get('heads_selected', []) if k == f.get('choice') else []
        self.detail.setText(
            f"후보 {k}  ·  "
            + (
                '   '.join(
                    f'{label} {a:.3f}'
                    for label, a in zip(
                        ('접촉', '도로', '신호', '속도', '진행', '안락', '양보', '연속', '가치'), heads
                    )
                )
                if heads
                else '세부 점수 기록 없음'
            )
            + '    관련 차량  '
            + ', '.join(map(str, f.get('relevant') or []))
        )

    def rate(self):
        if self.running and not self.paused:
            interval = 100
            if self.record and self.slider.value() < self.slider.maximum():
                i = self.slider.value()
                interval = 1000 * (self.record.index[i + 1][3] - self.record.index[i][3])
            self.timer.start(max(1, round(interval / (self.speed.currentData() or 100))))

    def tick(self):
        if self.busy or self.paused or not self.record:
            return
        if self.slider.value() < self.slider.maximum():
            self.slider.setValue(self.slider.value() + 1)
            self.rate()
        elif self.live:
            self.send()
        else:
            self.freeze()

    def freeze(self):
        if not self.record and not self.running:
            return
        self.paused = True
        self.timer.stop()
        self.running = True
        self.controls()

    def toggle(self):
        if self.paused:
            if not self.live and self.slider.value() == self.slider.maximum():
                self.slider.setValue(0)
            self.paused = False
            self.rate()
            self.controls()
        elif self.running:
            self.freeze()
        else:
            self.start()

    def step(self, delta):
        self.freeze()
        if delta > 0 and self.live and not self.busy and self.slider.value() == self.slider.maximum():
            self.send()
        else:
            self.slider.setValue(self.slider.value() + delta)

    def jump(self, sign):
        self.freeze()
        index = self.slider.value()
        choices = [i for i in self.marks.events if (i - index) * sign > 0]
        if choices:
            self.slider.setValue(min(choices) if sign > 0 else max(choices))

    def save(self):
        path, _ = QFileDialog.getSaveFileName(self, '화면 저장', str(self.folder / 'frame.png'), 'PNG (*.png)')
        if path and not self.canvas.grab().save(path):
            self.state.setText('PNG 저장 실패')

    def exited(self):
        if self.job:
            message = bytes(self.process.readAllStandardError()).decode('utf8', 'replace').strip()
            self.shutdown()
            self.state.setText(message.splitlines()[-1] if message else '관찰 실행기 종료')

    def shutdown(self):
        self.timer.stop()
        if self.job:
            self.job.Close()
            self.job = None
        if self.process.state() != QProcess.NotRunning:
            self.process.kill()
            self.process.waitForFinished()
        self.parent_record = None
        self.queue = []
        self.running = self.live = self.paused = self.busy = self.split = False
        self.controls()
        self.state.setText('중지됨')
