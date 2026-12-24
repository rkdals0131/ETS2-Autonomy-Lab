"""Exercise the recording and sensor controls with a fake controller and a withdrawn window.

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 구성요소 시험  [launcher](../../apps/launcher/launcher.py)
"""
from pathlib import Path
import json
import sys
import tempfile
import threading
import tkinter as tk
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import launcher  # noqa: E402


class FakeController:
    def __init__(self, config):
        self.config = config
        self.closed = threading.Event()
        self.show = None
        self.last_relay = 0.0
        self.drive_restart = False
        self.assist_choices = {**launcher.DEFAULT_CHOICES, "offset_value": 9.0}
        self.requests = []
        self.state = {"phase": "running", "message": "", "game": "", "relay": {}, "foxglove": False,
                      "sensors": {"camera": False, "lidar": False}, "assist": "off", "assist_note": "", "log_dir": "",
                      "recording": {"phase": "idle"}, "recording_error": "", "destination": None, "logs": []}

    def snapshot(self):
        return dict(self.state)

    def request(self, action, **values):
        self.requests.append((action, values))


def widgets(root):
    found = []
    for child in root.winfo_children():
        found.append(child)
        found += widgets(child)
    return found


class WindowTest(unittest.TestCase):
    def test_main_screen(self):
        """초기 센서 선택과 설정값 표시, 동일 버튼의 기록 시작과 중지, 누가 운전할지 고르기 확인"""

        def inspect(window, *args):
            window.withdraw()
            window.update_idletasks()
            controls = {str(w.cget("text")): w for w in widgets(window)
                        if w.winfo_class() in ("TButton", "TCheckbutton", "TRadiobutton")}
            offset = next(w for w in widgets(window) if w.winfo_class() == "TSpinbox")
            self.assertEqual(float(offset.get()), controller.assist_choices["offset_value"])
            record = controls["기록 시작"]
            record.invoke()
            controller.state["recording"] = {"phase": "recording"}
            record.invoke()
            controls["카메라"].invoke()
            controls["라이다"].invoke()
            for name in ("룰베이스", "신경망(기록만)", "신경망"):
                self.assertEqual(controls[name].instate(["selected"]), name == "룰베이스")
            for name in ("신경망", "신경망(기록만)", "룰베이스"):
                controls[name].invoke()
            controls["중지"].invoke()
            window.destroy()

        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "bridge.local.json"
            config.write_text(json.dumps({"rig": "r.json"}), encoding="utf-8")
            controller = FakeController(config)
            saved = tk.Tk.mainloop
            tk.Tk.mainloop = inspect
            try:
                launcher.show_window(controller)
            finally:
                tk.Tk.mainloop = saved
        self.assertEqual(controller.requests[0], ("sensors", {"camera": False, "lidar": True}))
        self.assertEqual([action for action, _ in controller.requests[1:3]], ["record_start", "record_stop"])
        self.assertEqual(controller.requests[3:], [
            ("sensors", {"camera": True, "lidar": True}),
            ("sensors", {"camera": True, "lidar": False}),
            ("driving", {"driving": "neural"}),
            ("driving", {"driving": "neural-record"}),
            ("driving", {"driving": "rules"}),
            ("stop", {}),
        ])


if __name__ == "__main__":
    unittest.main()
