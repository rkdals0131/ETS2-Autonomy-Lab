"""The game control presses (loader 0.50.0, core 0.68.0) name the same controls in the same order
everywhere: ot/native/drive_api.hpp (OtDriveControl, the loader's device and the core's press
action), ot/native/input_device.cpp (the semantical inputs the game sees), DriveCommand.msg's
counters (the mix in brackets), the relay's field table and otpy's press command. The pedal set
(controls that need the pedals) matches between the header and otpy.

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 통합 시험  [조작 입력](../../ot/native/drive_api.hpp)
"""
import re
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ot" / "py"))
from otpy import __main__ as otpy_main  # noqa: E402


def read(relative):
    return (ROOT / relative).read_text(encoding="utf-8")


class GameControlListsTest(unittest.TestCase):
    def setUp(self):
        header = read("ot/native/drive_api.hpp")
        names = re.search(r"ot_drive_control_names\[\]=\{(.*?)\};", header, re.S)
        self.assertIsNotNone(names)
        self.header = re.findall(r'"([a-z0-9]+)"', names.group(1))
        enum = re.search(r"enum class OtDriveControl:uint32_t \{(.*?)\};", header, re.S)
        self.enum = [name.strip() for name in enum.group(1).split(",") if name.strip() and name.strip() != "count"]
        pedals = re.search(r"ot_drive_pedal_controls=(.*?);", header, re.S)
        self.pedals = set(re.findall(r"OtDriveControl::([a-z0-9]+)", pedals.group(1)))

    def test_header_names_follow_the_enum(self):
        """이름과 열거형 순서 일치 [조작 입력](../../ot/native/drive_api.hpp)"""
        self.assertTrue(self.header)
        self.assertEqual(self.header, self.enum)

    def test_device_inputs_after_activate(self):
        """게임 장치에서 활성화 입력 뒤의 조작 순서 확인"""
        device = read("ot/native/input_device.cpp")
        inputs = re.findall(r'\{"([a-z0-9]+)","[^"]*",SCS_VALUE_TYPE_(?:bool|float)\}', device)
        self.assertEqual(inputs.index("activate"), 12)
        self.assertEqual(inputs[13:], self.header)

    def test_drive_command_counters(self):
        """주행 명령의 입력 카운터와 장치 조작 순서 대조"""
        message = read("ros2/src/ets2_msgs/msg/DriveCommand.msg")
        brackets = re.findall(r"^uint32 \w+_presses\s+# \[([a-z0-9]+)\]", message, re.M)
        self.assertEqual(brackets, self.header)

    def test_relay_field_table(self):
        """릴레이의 조작 필드 순서를 장치 정의와 대조"""
        relay = read("bridge/windows/ros_endpoint.cpp")
        table = re.search(r"control_fields\[\]=\{(.*?)\};", relay, re.S)
        self.assertEqual(re.findall(r'\{"([a-z0-9]+)",&Command::', table.group(1)), self.header)

    def test_otpy_press_command(self):
        """Python 조작 명령과 페달 필요 조건 대조"""
        self.assertEqual(list(otpy_main.CONTROL_NAMES), self.header)
        self.assertEqual(otpy_main.PEDAL_CONTROLS, self.pedals)
        self.assertNotIn("attach", self.pedals)
        self.assertIn("engine", self.pedals)


if __name__ == "__main__":
    unittest.main()
