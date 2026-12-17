"""검증 수준: 단위 시험

[관찰 탭](../../tools/catalog/observation.py) [워크벤치](../../tools/catalog/workbench.py)
[프레임 전달](../../apps/sim/viewer/frames.py) [화면](../../apps/sim/viewer/canvas.py)
[직렬화](../../apps/sim/viewer/figure.py) [주행 기록](../../apps/sim/viewer/replay.py)
"""
from pathlib import Path
import secrets
import sys

from PySide6.QtCore import QProcess
from PySide6.QtWidgets import QApplication
import pytest

from apps.sim.viewer.canvas import decode
from apps.sim.viewer.figure import encode
from apps.sim.viewer.frames import Stream


def test_latest_scene_is_self_contained():
    """읽지 않은 이전 장면을 덮어써도 새 장면의 경로와 차량 자세가 함께 전달된다."""
    name = secrets.token_hex(16)
    sender, reader = Stream(name), Stream(name)
    try:
        paths = [[(0, 0), (3, -2)], [], [(1, 2)]]
        box = (1, 2, -3, .5, 6, 2)
        for scene in ('이전', '다음'):
            sender.publish(encode(f'{scene}\nV3'.encode(), 1.5, 10, 0, 0, 2, 30, paths, [box]))
        packet = reader.take()
        scene, _, _, t, lines, boxes = decode(packet)
        assert (scene, t, boxes) == ('다음', 1.5, [box])
        assert [[p.toTuple() for p in line] for line in lines] == paths
        assert reader.take() is None
        with pytest.raises(ValueError):
            decode(packet[:-1])
    finally:
        sender.close()
        reader.close()


def test_tab_only_lists_development_scenes(monkeypatch):
    """관찰 탭을 여는 것만으로는 정책이나 시뮬레이터를 시작하지 않는다."""
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2]/'tools/catalog'))
    from observation import Observation
    app = QApplication.instance() or QApplication([])
    tab = Observation()
    assert tab.scenes.count() and tab.play.isEnabled()
    assert tab.process.state() == QProcess.NotRunning
    tab.close()


def test_job_close_releases_waiting_worker(monkeypatch):
    """작업 객체를 닫으면 입력을 기다리는 자식도 종료된다."""
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2]/'tools/catalog'))
    from observation import own_process
    process = QProcess()
    process.start(sys.executable, ['-'])
    try:
        assert process.waitForStarted()
        job = own_process(process.processId(), secrets.token_hex(16))
        job.Close()
        assert process.waitForFinished(5000)
    finally:
        if process.state() != QProcess.NotRunning:
            process.kill()
            process.waitForFinished()


def test_replay_transient_events_and_keyboard(tmp_path, monkeypatch):
    """두 차량 표본 사이의 짧은 정책 탈락도 보존하고 사건을 양방향으로 탐색한다."""
    import json
    from PySide6.QtTest import QTest
    from PySide6.QtCore import Qt

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2]/'tools/catalog'))
    from observation import Observation
    app = QApplication.instance() or QApplication([])
    rows = [dict(t=i*.2, ego=[i,0,0,5,i,0], acc=[6 if i==1 else 0]) for i in range(3)]
    decisions = [dict(t=i*.1, choice=-1 if i==1 else 3, measured_edge_m=.051 if i==1 else .05,
                      lever=-1 if i==1 else 0) for i in range(5)]
    for name, data in [('episode',rows),('mppi',decisions),('decisions',[dict(t=.2,event='red light crossed')])]:
        (tmp_path/(name+'.jsonl')).write_text(''.join(json.dumps(x)+'\n' for x in data))
    metrics = tmp_path/'metrics.json'
    metrics.write_text(json.dumps(dict(end_reason='collision',collisions=1,red_violations=1)))
    tab = Observation()
    try:
        tab.load(metrics)
        tab.show()
        tab.activateWindow()
        app.processEvents()
        assert tab.marks.events == {1:[3,4,5],2:[1,2,6],4:[0]}
        tab.jump(1)
        assert tab.canvas.frame[0]['choice'] == -1
        QTest.keyClick(tab,Qt.Key_Right)
        assert tab.canvas.frame[0]['jerk'] == 5.
        QTest.keyClick(tab,Qt.Key_Left)
        assert tab.slider.value() == 1
        tab.slider.setValue(4)
        tab.jump(-1)
        assert tab.slider.value() == 2
        QTest.keyClick(tab,Qt.Key_Space)
        assert not tab.paused
        QTest.keyClick(tab,Qt.Key_Space)
        assert tab.paused and tab.process.state()==QProcess.NotRunning
    finally:
        tab.shutdown()
        tab.close()


def test_tile_events_follow_selected_slot(tmp_path, monkeypatch):
    """두 번째 격자의 타일을 확대해도 다른 슬롯의 충돌로 점프하지 않으며 복귀하면 시점을 유지한다."""
    from PySide6.QtTest import QTest
    from PySide6.QtCore import Qt
    from apps.sim.viewer.replay import append

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2]/'tools/catalog'))
    from observation import Observation

    path = tmp_path/'drive.b3'
    previous = {}
    with path.open('wb') as output:
        for i in range(3):
            frames = [dict(t=i*.1, name=str(j), v=1., a=0., distance=i*.1, collisions=int(i>0 and j==4),
                           red=int(i==2 and j==5)) for j in range(8)]
            append(output, frames, previous)
    app = QApplication.instance() or QApplication([])
    tab = Observation()
    try:
        tab.load(path)
        tab.show()
        tab.activateWindow()
        tab.grid.setCurrentIndex(1)
        tab.page.setCurrentIndex(1)
        app.processEvents()
        assert tab.marks.events == {1:[0], 2:[1]}
        cell = list(tab.canvas.cells())[1][2]
        QTest.mouseClick(tab.canvas, Qt.LeftButton, pos=cell.center())
        assert tab.canvas.focus == 5
        tab.jump(1)
        assert tab.slider.value() == 2
        QTest.keyClick(tab, Qt.Key_Escape)
        assert tab.slider.value() == 2
        assert [i for i,_,_ in tab.canvas.cells()] == [4,5,6,7]
    finally:
        tab.shutdown()
        tab.close()
