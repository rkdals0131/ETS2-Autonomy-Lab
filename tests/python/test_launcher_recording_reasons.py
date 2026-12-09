"""The launcher's part of the richer recordings (P1-10) without ROS: the map files node's command line,
and the recorded topics with drive_speed's and the planner's reasons and the provider's map files,
kept in groups that make up the state profile (the relay's further topics go into their group).

Run: py -3 -m unittest discover -s tests/python -v
"""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import bag_recording  # noqa: E402
import launcher  # noqa: E402


class MapFilesCommandTest(unittest.TestCase):
    def test_command_line(self):
        lane = Path("bridge") / "recordings" / "gt-path" / "follow-lane.json"
        self.assertEqual(launcher.map_files_command(lane),
                         ["ros2", "run", "ets2_autonomy", "map_files", "--ros-args", "-p", "path_file:=" + str(lane)])


class RecordedReasonsTest(unittest.TestCase):
    def test_reasons_and_map_files_are_recorded(self):
        topics = bag_recording.STATE_TOPICS
        for topic in ("/ets2/drive/debug", "/ets2/planning/debug", "/ets2/map/lane_file/main", "/ets2/map/lane_file/left",
                      "/ets2/map/lane_file/right", "/ets2/map/route", "/ets2/map/scene"):
            self.assertIn(topic, topics)
        self.assertEqual(len(topics), len(set(topics)))

    def test_state_profile_is_its_groups(self):
        groups = (bag_recording.RELAY_TOPICS, bag_recording.RELAY_EXTRA_TOPICS, bag_recording.DRIVE_TOPICS,
                  bag_recording.PLANNER_TOPICS, bag_recording.DEBUG_TOPICS, bag_recording.MAP_TOPICS, bag_recording.PERCEPTION_TOPICS)
        self.assertEqual(bag_recording.STATE_TOPICS, [t for group in groups for t in group])
        # The topics recorded before P1-10 are all still there.
        before = {"/clock", "/tf", "/tf_static", "/ets2/vehicle/state", "/ets2/vehicle/actuation", "/ets2/vehicle/powertrain",
                  "/ets2/drive/state", "/ets2/drive/command", "/ets2/ground_truth/ego/pose", "/ets2/imu/data_raw", "/ets2/wheels/state",
                  "/ets2/wheels/odometry", "/ets2/gnss/fix", "/ets2/sensors/config", "/diagnostics", "/ets2/drive/assist",
                  "/ets2/drive/lane", "/ets2/drive/plan", "/ets2/drive/mpc_plan", "/ets2/ground_truth/traffic",
                  "/ets2/ground_truth/semaphores", "/ets2/planning/behavior", "/ets2/planning/turn_signal", "/ets2/planning/stop",
                  "/ets2/planning/policy", "/ets2/planning/activate", "/ets2/ground_truth/trailer/pose", "/ets2/game/events"}
        self.assertLessEqual(before, set(bag_recording.STATE_TOPICS))
        added = {"/ets2/drive/debug", "/ets2/planning/debug", "/ets2/map/lane_file/main", "/ets2/map/lane_file/left",
                 "/ets2/map/lane_file/right", "/ets2/map/route", "/ets2/map/scene", "/ets2/planning/yard_path", "/ets2/planning/yard_status",
                 "/ets2/perception/occupancy", "/ets2/perception/occupancy_near", "/ets2/perception/blocked_m",
                 "/ets2/planning/mppi"}
        self.assertLessEqual(added, set(bag_recording.STATE_TOPICS))
        self.assertEqual(set(bag_recording.STATE_TOPICS), before | added | set(bag_recording.RELAY_EXTRA_TOPICS))


if __name__ == "__main__":
    unittest.main()
