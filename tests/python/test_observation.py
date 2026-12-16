"""검증 수준: 단위 시험

[관찰 탭](../../tools/catalog/observation.py) [워크벤치](../../tools/catalog/workbench.py)
[프레임 전달](../../apps/sim/viewer/frames.py) [화면](../../apps/sim/viewer/canvas.py)
[직렬화](../../apps/sim/viewer/figure.py)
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
