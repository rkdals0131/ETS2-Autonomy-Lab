"""Live V3 observations. Creating the tab only reads development plans."""
import json
from pathlib import Path
import secrets
import struct
import sys

from PySide6.QtCore import QProcess, QProcessEnvironment, Qt, QTimer
from PySide6.QtWidgets import (QComboBox, QFileDialog, QHBoxLayout, QLabel, QPushButton,
                               QSizePolicy, QVBoxLayout, QWidget)
import win32api
import win32con
import win32job

from development import development, new_observation, read_plan

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'apps/sim'))
from viewer.canvas import Canvas
from viewer.frames import ADVANCE, NEXT, PAUSE, RATE, READY, Stream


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


class Observation(QWidget):
    def __init__(self):
        super().__init__()
        self.job = self.stream = None
        self.running = self.paused = False
        self.process = QProcess(self)
        self.process.setWorkingDirectory(str(ROOT))
        env = QProcessEnvironment.systemEnvironment()
        for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'PYTHONUTF8'):
            env.insert(key, '1')
        self.process.setProcessEnvironment(env)
        self.process.readyReadStandardOutput.connect(self.progress)
        self.process.finished.connect(self.exited)
        self.timer = QTimer(self, interval=16, timerType=Qt.PreciseTimer)
        self.timer.timeout.connect(self.receive)
        self.canvas = Canvas()
        self.scenes = QComboBox()
        self.model = QComboBox()
        self.model.addItem('계획 기본 모델')
        self.browse = QPushButton('모델 선택…', clicked=self.choose_model)
        self.speed = QComboBox()
        for text, rate in [('1×', 1), ('2×', 2), ('최대 속도', 0)]:
            self.speed.addItem(text, rate)
        self.speed.currentIndexChanged.connect(self.rate)
        self.play = QPushButton('재생', clicked=self.start)
        self.pause = QPushButton('일시정지', clicked=self.toggle)
        self.stop = QPushButton('중지', clicked=self.shutdown)
        self.next = QPushButton('다음 장면', clicked=self.advance)
        self.png = QPushButton('PNG 저장', clicked=self.save)
        self.state = QLabel()
        self.state.setTextFormat(Qt.PlainText)
        self.state.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        layout = QVBoxLayout(self)
        bar = QHBoxLayout()
        layout.addLayout(bar)
        for widget in (self.scenes, self.model, self.browse, self.play, self.pause, self.stop,
                       self.speed, self.next, self.png):
            bar.addWidget(widget, 1 if widget in (self.scenes, self.model) else 0)
        layout.addWidget(self.canvas, 1)
        layout.addWidget(self.state)
        for plan in sorted((ROOT/'apps/sim/scenarios').glob('*.json')):
            try:
                runs = read_plan(plan)['runs']
            except (OSError, ValueError, KeyError):
                continue
            if all(r.get('policy') == 'v3' for r in runs):
                self.scenes.addItem(f'{plan.stem} · 전체 {len(runs)}장면', runs)
                for run in runs:
                    self.scenes.addItem(f'{plan.stem} · {run.get("case") or run["name"]}', [run])
        self.controls()

    def controls(self):
        for widget in (self.scenes, self.browse, self.model):
            widget.setEnabled(not self.running)
        self.play.setEnabled(bool(self.scenes.count()) and (not self.running or self.paused))
        self.pause.setEnabled(self.running and not self.paused)
        self.stop.setEnabled(self.job is not None)
        self.next.setEnabled(self.running and 0 <= self.index < len(self.runs)-1)
        self.png.setEnabled(bool(self.canvas.frame))

    def choose_model(self):
        model, _ = QFileDialog.getOpenFileName(self, '개발용 V3 모델', str(ROOT/'apps/learn/runs'), '*.pt')
        if model:
            if self.model.findData(model) < 0:
                self.model.addItem('/'.join(Path(model).parts[-4:]), model)
            self.model.setCurrentIndex(self.model.findData(model))

    def observe(self, run):
        if self.running:
            self.state.setText("현재 관찰을 중지한 뒤 다른 주행을 선택하세요.")
            return
        for i in range(self.scenes.count()):
            if self.scenes.itemData(i) == [run]:
                self.scenes.setCurrentIndex(i)
                break
        else:
            self.scenes.addItem(run['name'], [run])
            self.scenes.setCurrentIndex(self.scenes.count()-1)
        self.start()

    def start(self):
        if self.paused:
            self.toggle()
            return
        try:
            model = self.model.currentData()
            self.runs = [dict(run, model=model or run.get('model')) for run in self.scenes.currentData()]
            if not development(self.runs):
                raise ValueError('공식 평가 조건은 관찰할 수 없습니다.')
            for run in self.runs:
                path = (ROOT/(run['model'] or '')).resolve()
                if not development(path) or path.suffix.lower() != '.pt' or not path.is_file():
                    raise ValueError(f'개발용 모델을 확인하세요 · {path}')
                run['model'] = path.relative_to(ROOT).as_posix() if path.is_relative_to(ROOT) else str(path)
            plan = new_observation(self.runs)
            if self.job is None:
                name = secrets.token_hex(16)
                self.stream = Stream(name)
                self.process.start(sys.executable, ['apps/sim/python/observation.py', name])
                if not self.process.waitForStarted():
                    raise OSError(self.process.errorString())
                self.job = own_process(self.process.processId(), name+'-job')
            self.stream.data[READY] = 0
            self.folder = plan.parent
            self.canvas.frame = None
            self.canvas.update()
            self.index = -1
            self.running = True
            self.rate()
            self.process.write((json.dumps(str(plan))+'\n').encode())
            self.state.setText('준비 중 · '+str(self.folder))
            self.timer.start()
            self.controls()
        except (OSError, ValueError, win32api.error) as error:
            self.shutdown()
            self.state.setText(str(error))

    def receive(self):
        try:
            self.canvas.receive(self.stream)
            self.png.setEnabled(bool(self.canvas.frame))
        except (ValueError, struct.error) as error:
            self.shutdown()
            self.state.setText(f'관찰 프레임 오류 · {error}')

    def rate(self):
        if self.stream:
            self.stream.data[RATE] = PAUSE if self.paused else self.speed.currentData()

    def toggle(self):
        self.paused = not self.paused
        self.rate()
        self.controls()

    def advance(self):
        self.stream.data[ADVANCE] = NEXT
        self.paused = False
        self.rate()
        self.next.setEnabled(False)

    def progress(self):
        while self.process.canReadLine():
            msg = bytes(self.process.readLine()).strip()
            if msg == b'done':
                self.receive()
                if not self.job:
                    return
                self.timer.stop()
                self.running = self.paused = False
                self.state.setText('재생 완료 · '+str(self.folder))
            else:
                self.index = int(msg)
                self.state.setText(f'{self.index+1} / {len(self.runs)}   {self.runs[self.index]["name"]} · {self.folder}')
            self.controls()

    def save(self):
        try:
            self.state.setText('저장 완료 · '+str(self.canvas.save(self.folder)))
        except (ValueError, OSError) as error:
            self.state.setText(f'PNG 저장 실패 · {error}')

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
        if self.stream:
            self.stream.close()
            self.stream = None
        self.running = self.paused = False
        self.controls()
        self.state.setText('중지됨')
