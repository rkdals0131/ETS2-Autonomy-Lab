"""The LiDAR fixtures of lidar_input_test, from two recordings in bridge/recordings (not in git).

  lidar-L_F-beams.cdr             L_F's /beams of 20261207-213520 as recorded (the relay's CDR).
  lidar-L_F-range-compressed.cdr  its 10th /range/compressed as recorded.
  lidar-L_F-range-compressed.json that image decoded by apps/learn/bev/lidar_range.py: per-row sums
                                  and the count of beams without a return.
  lidar-L_F-points.range          the 20th L_F /points of 20261207-145158 (before the range topics) as
                                  a compressed range image: its status-0 ranges in centimetres,
                                  encoded by lidar_range.py.
  lidar-L_F-points.json           that cloud's returned beam count and every 50th returned point.

Run with a Python that has numpy, mcap and mcap_ros2 (apps/learn/.venv-cuda):
  python -I make_lidar_fixtures.py [recordings directory, default bridge/recordings]
"""
import json
from pathlib import Path
import sys

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
sys.path.insert(0, str(ROOT / "apps" / "learn" / "bev"))
import lidar_range  # noqa: E402

RECORDINGS = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "bridge" / "recordings"
RANGE_BAG = RECORDINGS / "20261207-213520-df755633" / "bag" / "bag_0.mcap"
POINTS_BAG = RECORDINGS / "20261207-145158-d3706e69" / "bag" / "bag_0.mcap"


def nth(bag, topic, n):
    with open(bag, "rb") as f:
        seen = 0
        for _, _, message, decoded in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages(topics=[topic]):
            seen += 1
            if seen == n:
                return bytes(message.data), decoded
    raise SystemExit(f"{bag}: fewer than {n} messages on {topic}")


def main():
    beams_cdr, beams = nth(RANGE_BAG, "/ets2/lidar/L_F/beams", 1)
    (HERE / "lidar-L_F-beams.cdr").write_bytes(beams_cdr)
    table = lidar_range.beam_table(beams)

    range_cdr, compressed = nth(RANGE_BAG, "/ets2/lidar/L_F/range/compressed", 10)
    (HERE / "lidar-L_F-range-compressed.cdr").write_bytes(range_cdr)
    cm = lidar_range.range_image(compressed)
    (HERE / "lidar-L_F-range-compressed.json").write_text(json.dumps({
        "format": compressed.format,
        "no_range": int((cm == lidar_range.NO_RANGE).sum()),
        "row_sums": [int(v) for v in cm.astype(np.uint64).sum(axis=1)],
    }, indent=1) + "\n", encoding="utf-8", newline="\n")

    _, cloud = nth(POINTS_BAG, "/ets2/lidar/L_F/points", 20)
    rows = np.frombuffer(bytes(cloud.data), dtype=np.uint8).reshape(cloud.height, cloud.row_step)
    fields = {f.name: f.offset for f in cloud.fields}
    points = rows[:, :cloud.width * cloud.point_step].reshape(-1, cloud.point_step)
    f32 = lambda name: points[:, fields[name]:fields[name] + 4].copy().view("<f4").ravel()
    xyz = np.stack([f32("x"), f32("y"), f32("z")], axis=1)
    ranges, status = f32("range"), points[:, fields["status"]]
    returned = status == 0
    if not np.array_equal(returned, np.isfinite(xyz[:, 0])):
        raise SystemExit("finite points and status 0 differ")
    # The rig of both recordings: each recorded point is its beam's direction times its range.
    mismatch = np.abs(xyz[returned] / ranges[returned, None] - table.reshape(-1, 3)[returned]).max()
    if mismatch > 1e-5:
        raise SystemExit(f"the beam tables of the two recordings differ ({mismatch})")
    image = lidar_range.range_cm(np.where(returned, ranges, np.nan)).reshape(cloud.height, cloud.width)
    (HERE / "lidar-L_F-points.range").write_bytes(lidar_range.encode_delta_shuffle(image))
    index = np.flatnonzero(returned)[::50]
    (HERE / "lidar-L_F-points.json").write_text(json.dumps({
        "format": f"{lidar_range.COMPRESSED_FORMAT_PREFIX}{cloud.height}x{cloud.width}",
        "returned": int(returned.sum()),
        "samples": [[int(i), *(float(v) for v in xyz[i])] for i in index],
    }) + "\n", encoding="utf-8", newline="\n")
    print(f"beam table {table.shape}, {returned.sum()} returns, {len(index)} samples, direction mismatch {mismatch:.2e}")


if __name__ == "__main__":
    main()
