"""The environment of the launcher's children: ROS 2 over UDP on 127.0.0.1, without Fast DDS shared memory.

pixi's activation sets the same values; the launcher sets them again so a launcher started from another
shell still gives its children bridge/config/fastdds.xml. rmw_fastrtps adds a shared-memory transport of
its own under ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST whatever the profile says, and
FASTDDS_BUILTIN_TRANSPORTS=UDPv4 holds for a participant that reads no profile.
"""
import os
from pathlib import Path

PROFILE = Path(__file__).resolve().parents[2] / "bridge" / "config" / "fastdds.xml"


def ros_environment(base=None):
    """A copy of base (os.environ) for a child process."""
    env = dict(os.environ if base is None else base)
    env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(PROFILE)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "SYSTEM_DEFAULT"
    env["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
    return env
