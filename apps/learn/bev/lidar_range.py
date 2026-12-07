"""LiDAR points from the compact recording topics, without ROS.

    /ets2/lidar/<name>/range  sensor_msgs/Image 16UC1: range in whole centimetres per beam, NO_RANGE
                              for a beam without a return; rows and columns as in /points.
    /ets2/lidar/<name>/beams  sensor_msgs/PointCloud2 x, y, z float32 (latched, once per recording):
                              the unit direction of each beam in the same layout.

points(range_image(m_range), beam_table(m_beams)) gives the (rows, columns, 3) points in metres in
the LiDAR's frame (header.frame_id), NaN where there is no return. The messages are the decoded
objects of mcap_ros2 (or rclpy); only their fields are read.
"""
import numpy as np

NO_RANGE = 65535
_FLOAT32 = 7
COMPRESSED_FORMAT_PREFIX = "16UC1; delta_zigzag_shuffle;"


def range_cm(range_m):
    """Ranges in metres to the range image's centimetres: rounded, NO_RANGE when not finite, negative or too far."""
    cm = np.round(np.asarray(range_m, dtype=np.float64) * 100)
    with np.errstate(invalid="ignore"):
        valid = np.isfinite(cm) & (cm >= 0) & (cm < NO_RANGE)
    return np.where(valid, cm, NO_RANGE).astype(np.uint16)


def encode_delta_shuffle(cm):
    """Lossless horizontal modular int16 delta + ZigZag + byte-plane shuffle for uint16 (height, width)."""
    arr = np.asarray(cm, dtype=np.uint16)
    if arr.ndim != 2:
        raise ValueError(f"expected 2D uint16 array, got shape {arr.shape}")
    prev = np.zeros_like(arr)
    prev[:, 1:] = arr[:, :-1]
    diff = (arr - prev).view(np.int16)
    zz = ((diff.view(np.uint16) << np.uint16(1)) ^ (diff >> np.int16(15)).view(np.uint16)).astype(np.uint16)
    lo = (zz & np.uint16(0xFF)).astype(np.uint8).ravel()
    hi = (zz >> np.uint16(8)).astype(np.uint8).ravel()
    return lo.tobytes() + hi.tobytes()


def decode_delta_shuffle(data, height, width):
    """Inverse of encode_delta_shuffle: returns (height, width) uint16."""
    count = int(height) * int(width)
    raw = np.frombuffer(bytes(data), dtype=np.uint8)
    if raw.size < count * 2:
        raise ValueError("compressed range image shorter than height * width * 2")
    lo = raw[:count].astype(np.uint16)
    hi = raw[count:count * 2].astype(np.uint16)
    zz = lo | (hi << np.uint16(8))
    diff = ((zz >> np.uint16(1)) ^ (-(zz & np.uint16(1)).astype(np.int16)).view(np.uint16)).reshape(height, width)
    return np.cumsum(diff, axis=1, dtype=np.uint16)


def range_image(message):
    """A 16UC1 Image or delta_zigzag_shuffle CompressedImage as a (height, width) uint16 array."""
    fmt = getattr(message, "format", None)
    if fmt is not None:
        if not fmt.startswith(COMPRESSED_FORMAT_PREFIX):
            raise ValueError(f"compressed range format {fmt!r}, expected prefix {COMPRESSED_FORMAT_PREFIX!r}")
        dims = fmt[len(COMPRESSED_FORMAT_PREFIX):].split("x")
        if len(dims) != 2:
            raise ValueError(f"compressed range format missing HxW: {fmt!r}")
        return decode_delta_shuffle(message.data, int(dims[0]), int(dims[1]))
    if message.encoding != "16UC1":
        raise ValueError(f"range image encoding {message.encoding!r}, expected 16UC1")
    dtype = np.dtype(">u2" if message.is_bigendian else "<u2")
    if message.step < message.width * 2 or len(message.data) < message.step * message.height:
        raise ValueError("range image data shorter than its step and height")
    rows = np.frombuffer(bytes(message.data), dtype=np.uint8)[:message.step * message.height].reshape(message.height, message.step)
    return rows[:, :message.width * 2].copy().view(dtype).astype(np.uint16)


def beam_table(message):
    """A PointCloud2 with float32 x, y, z as a (height, width, 3) float32 array."""
    fields = {f.name: f for f in message.fields}
    for name in ("x", "y", "z"):
        if name not in fields or fields[name].datatype != _FLOAT32:
            raise ValueError(f"beam table without a float32 field {name}")
    if message.is_bigendian:
        raise ValueError("big-endian beam table")
    count = message.height * message.width
    raw = np.frombuffer(bytes(message.data), dtype=np.uint8)
    rows = raw[:message.row_step * message.height].reshape(message.height, message.row_step)
    points = rows[:, :message.width * message.point_step].reshape(count, message.point_step)
    xyz = np.stack([points[:, fields[n].offset:fields[n].offset + 4].copy().view("<f4").ravel() for n in ("x", "y", "z")], axis=1)
    return xyz.reshape(message.height, message.width, 3)


def points(range_image_cm, beams):
    """(rows, columns, 3) float32 points in metres: each beam's direction times its range; NaN without a return."""
    range_image_cm = np.asarray(range_image_cm)
    beams = np.asarray(beams, dtype=np.float32)
    if beams.shape != range_image_cm.shape + (3,):
        raise ValueError(f"range image {range_image_cm.shape} and beam table {beams.shape} differ")
    metres = range_image_cm.astype(np.float32) / np.float32(100)
    metres[range_image_cm == NO_RANGE] = np.nan
    return beams * metres[..., None]
