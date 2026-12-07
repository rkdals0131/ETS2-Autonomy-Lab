"""The launcher's window built once, withdrawn, around a controller that starts nothing: the main screen
holds start/stop, the camera and LiDAR (LiDAR checked), one recording button, the speed offset and the
log path and settings buttons, and no other choice.

Run: py -3 -m unittest discover -s tests/python -v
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
        built = {}

        def inspect(window, *args):
            window.withdraw()
            window.update_idletasks()
            built["widgets"] = [(w.winfo_class(), str(w.cget("text")) if "text" in w.keys() else "") for w in widgets(window)]
            built["buttons"] = {str(w.cget("text")): w for w in widgets(window) if w.winfo_class() == "TButton"}
            built["spin"] = [w.get() for w in widgets(window) if w.winfo_class() == "TSpinbox"]
            record = built["buttons"]["기록 시작"]
            record.invoke()
            controller.state["recording"] = {"phase": "recording"}
            record.invoke()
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
        kinds = [kind for kind, _ in built["widgets"]]
        # Running: the start button reads stop.
        self.assertEqual(sorted(text for kind, text in built["widgets"] if kind == "TButton"),
                         sorted(["중지", "기록 시작", "복사", "복사", "설정 파일 열기"]))
        self.assertEqual(sorted(text for kind, text in built["widgets"] if kind == "TCheckbutton"), ["라이다", "카메라"])
        self.assertNotIn("TRadiobutton", kinds)
        self.assertEqual(built["spin"], ["9"])
        # The window tells the controller its sensors at once (LiDAR on, the camera off), then the button
        # starts a recording and, while one is written, stops it.
        self.assertEqual(controller.requests[0], ("sensors", {"camera": False, "lidar": True}))
        self.assertEqual([action for action, _ in controller.requests[1:]], ["record_start", "record_stop"])


if __name__ == "__main__":
    unittest.main()
