"""The launcher's children and every process started with pixi's environment run ROS 2 over UDP without
Fast DDS shared memory (bridge/config/fastdds.xml, ros_transport.py), and talk to each other. The ROS cases need rclpy (pixi's Python:
pixi run test-python); with another Python they are skipped.

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 통합 시험  [launcher](../../apps/launcher/launcher.py) [bag_recording](../../apps/launcher/bag_recording.py) [ros_transport](../../apps/launcher/ros_transport.py)
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import bag_recording  # noqa: E402
import launcher  # noqa: E402
import ros_transport  # noqa: E402

KEYS = ("FASTRTPS_DEFAULT_PROFILES_FILE", "ROS_AUTOMATIC_DISCOVERY_RANGE", "FASTDDS_BUILTIN_TRANSPORTS", "PATH")
PRINT_ENV = f"import json, os; print(json.dumps({{k: os.environ.get(k) for k in {KEYS!r}}}))"
# A ROS 2 child: "pub" sends 40 messages of 1 KB at 10 Hz once matched, "sub" counts them.
ROS_CHILD = r"""
import sys, time, rclpy
from std_msgs.msg import UInt8MultiArray
rclpy.init()
node = rclpy.create_node("transport_" + sys.argv[1])
count = 0
def received(message):
    global count
    count += 1
if sys.argv[1] == "pub":
    publisher = node.create_publisher(UInt8MultiArray, "/transport_probe", 10)
    end, matched = time.time() + 10, None
    while time.time() < end and count < 40:
        if matched is None and publisher.get_subscription_count():
            matched = time.time()
        if matched is not None and time.time() > matched + 1:  # the reader has matched this writer too
            publisher.publish(UInt8MultiArray(data=bytes(1000)))
            count += 1
        rclpy.spin_once(node, timeout_sec=0.1)
else:
    node.create_subscription(UInt8MultiArray, "/transport_probe", received, 10)
    end = time.time() + 12
    while time.time() < end and count < 40:
        rclpy.spin_once(node, timeout_sec=0.1)
print(count, flush=True)
rclpy.shutdown()
"""
DOMAIN = 89
try:
    import rclpy  # noqa: F401
    HAS_ROS = True
except ImportError:
    HAS_ROS = False


class EnvironmentTest(unittest.TestCase):
    def test_job_child_gets_the_udp_environment(self):
        """런처 자식에게 UDP 전송 설정 전달"""
        job = launcher.Job()
        try:
            child = job.popen([sys.executable, "-c", PRINT_ENV], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              text=True, creationflags=subprocess.CREATE_NO_WINDOW)
            with child.stdout:
                env = json.loads(child.stdout.readline())
            child.wait(timeout=10)
        finally:
            job.close()
        self.assertEqual(env["FASTRTPS_DEFAULT_PROFILES_FILE"], str(ros_transport.PROFILE))
        self.assertTrue(ros_transport.PROFILE.is_file())
        self.assertEqual(env["ROS_AUTOMATIC_DISCOVERY_RANGE"], "SYSTEM_DEFAULT")
        self.assertEqual(env["FASTDDS_BUILTIN_TRANSPORTS"], "UDPv4")
        self.assertEqual(env["PATH"], os.environ.get("PATH"))  # the rest inherited

    def test_recorder_gets_the_udp_environment(self):
        """녹화 프로세스의 UDP 환경 전달"""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "bridge.local.json").write_text(json.dumps({"recording_root": str(root)}), encoding="utf-8")
            options = []

            class Job:
                def popen(self, command, **kwargs):
                    options.append(kwargs)
                    return type("Process", (), {"pid": 1234})()

            recording = bag_recording.BagRecording(root / "bridge.local.json", Job())
            recording.start("state")
            recording.process = None
        self.assertEqual(options[0]["env"]["FASTRTPS_DEFAULT_PROFILES_FILE"], str(ros_transport.PROFILE))
        self.assertEqual(options[0]["env"]["ROS_AUTOMATIC_DISCOVERY_RANGE"], "SYSTEM_DEFAULT")


def shm_port_files(directory):
    """Fast DDS shared-memory port files of DOMAIN (fastrtps_port<port>, ports 7400 + 250 * domain onwards)."""
    first = 7400 + 250 * DOMAIN
    found = set()
    for name in os.listdir(directory) if directory.is_dir() else []:
        digits = name.removeprefix("fastrtps_port").split("_")[0]
        if name.startswith("fastrtps_port") and digits.isdigit() and first <= int(digits) < first + 250:
            found.add(name)
    return found


@unittest.skipUnless(HAS_ROS, "rclpy not importable (run with pixi's Python)")
class RosTransportTest(unittest.TestCase):
    def exchange(self, pub_env, sub_env):
        """(sent, received, shared-memory port files of DOMAIN seen while they ran)."""
        directory = launcher.fastdds_shm_directory()
        seen = set()
        def process(role, env):
            return subprocess.Popen([sys.executable, "-c", ROS_CHILD, role], stdout=subprocess.PIPE, text=True,
                                    env=dict(env, ROS_DOMAIN_ID=str(DOMAIN)))

        # Fast DDS logs its errors on stdout too. The count is the last line.
        with process("sub", sub_env) as sub, process("pub", pub_env) as pub:
            while pub.poll() is None or sub.poll() is None:
                seen |= shm_port_files(directory)
                time.sleep(0.2)
            sent, received = (int(child.stdout.read().strip().splitlines()[-1]) for child in (pub, sub))
            return sent, received, seen

    def test_udp_children_use_no_shared_memory(self):
        """공유 메모리 없이 ROS 메시지 송수신"""
        env = ros_transport.ros_environment()
        sent, received, files = self.exchange(env, env)
        self.assertEqual(sent, 40)
        self.assertEqual(received, 40)
        self.assertEqual(files, set())
        # pixi's environment opens no shared-memory ports of the domain either.
        _, received, files = self.exchange(os.environ, os.environ)
        self.assertEqual(received, 40)
        self.assertEqual(files, set())

    def test_udp_child_and_a_pixi_process_talk(self):
        """런처와 Pixi 실행 환경 사이의 UDP 통신"""
        udp = ros_transport.ros_environment()
        for pub_env, sub_env in ((udp, os.environ), (os.environ, udp)):
            sent, received, _ = self.exchange(pub_env, sub_env)
            self.assertEqual(sent, 40)
            self.assertEqual(received, 40)


if __name__ == "__main__":
    unittest.main()
