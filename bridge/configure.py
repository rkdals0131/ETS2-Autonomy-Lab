"""Create the local relay settings file; tracked configuration stays untouched.

duration_s is how long one relay run lasts (it must be positive; the relay exits with code
0 when it runs out and the launcher stops everything). The launcher keeps the relay
resident, so the default is one day (86400 s); use a short value only for a bounded
capture run.

The sensor rig is a per-truck calibration: --rig picks it. The default stays fh4
(vehicle.volvo.fh16_2012); the reference truck used for system identification and the
assistance is the Scania S 2016 (vehicle.scania.s_2016), --rig scania-s. With another truck
the relay runs without cameras and LiDAR and says so.

The cadences preview_hz, preview_still_hz, lidar_range_hz and lidar_range_still_hz are left out: the
launcher writes its defaults into relay.local.json (apps/launcher/launcher.py relay_settings) unless this
file sets them. The relay alone without them: preview 10 Hz (no slowing while standing), range 2/0.5 Hz.
"""
import argparse
import json
from pathlib import Path

RIGS = {"fh4": "../../ot/presets/phase1-highway-fh4-private.json",
        "scania-s": "../../ot/presets/phase1-highway-scania-s-private.json"}

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0], epilog=__doc__.split("\n", 2)[2],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--rig", choices=sorted(RIGS), default="fh4",
                    help="sensor calibration of the truck you drive (default fh4; the calibrated Scania S 2016 is scania-s)")
parser.add_argument("--duration-s", type=float, default=86400.0,
                    help="relay run length in seconds (default 86400, one day, for the resident launcher)")
args = parser.parse_args()
if not args.duration_s > 0:
    parser.error("--duration-s must be positive")
path = Path(__file__).parent / "config" / "bridge.local.json"
if path.exists():
    raise SystemExit(f"Existing settings preserved: {path}")
path.write_text(json.dumps({
    "gt_localization_tf": True,
    "rig": RIGS[args.rig], "slots": [3, 4, 6, 7],
    "lidar": "../../ot/presets/phase1-lidar-private.json",
    "duration_s": args.duration_s, "color_gain": 1.0, "auto_exposure": True, "shared_gpu": True,
    "camera_hz": 30, "lidar_hz": 10,
    "lidar_preview_stride": 4, "capture_warmup": True,
    "imu_mount_base_m": [0, 0, 1], "gnss_mount_base_m": [0, 0, 1],
    "gnss_reference_lla": [0, 0, 0],
}, indent=2) + "\n", encoding="utf-8")
print(path)
print(f"rig {args.rig} ({RIGS[args.rig]}), duration_s {args.duration_s:g}; change either in this file")
