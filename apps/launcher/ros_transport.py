"""The environment of the launcher's children: ROS 2 over UDP on 127.0.0.1, without Fast DDS shared memory.

rmw_fastrtps adds a shared-memory transport of its own under ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
(pixi's setting) whatever the profile says, so the children run with SYSTEM_DEFAULT and take their
transports from fastdds_udp.xml alone. FASTDDS_BUILTIN_TRANSPORTS=UDPv4 holds for a participant that
reads no profile. Processes started outside the launcher (pixi's LOCALHOST and bridge/config/fastdds.xml)
still reach these over UDP.
"""
import os
from pathlib import Path

PROFILE = Path(__file__).resolve().parent / "fastdds_udp.xml"


def ros_environment(base=None):
    """A copy of base (os.environ) for a child process."""
    env = dict(os.environ if base is None else base)
    env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(PROFILE)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "SYSTEM_DEFAULT"
    env["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
    return env
