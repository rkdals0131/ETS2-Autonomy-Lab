"""lidar_range against hand values and against the points of a real recording.
From apps/learn:
    .venv-cuda\\Scripts\\python -m unittest -v bev.test_lidar_range

The recording test reads bridge/recordings/20261207-145158-d3706e69 (5.9 s, the three LiDARs' full
points, truck standing); skipped when it is absent. Expected values there are the recorded x, y, z:
the range image and the beam table are built from the recorded range and from the recorded
direction (x, y, z / range) of the first frame in which each beam returned, then rebuilt.

검증 수준: 단위 시험  [lidar_range](lidar_range.py)
"""
import math
import pathlib
import types
import unittest

import numpy as np

from bev import lidar_range

ROOT = pathlib.Path(__file__).resolve().parents[3]
RECORDING = ROOT / "bridge" / "recordings" / "20261207-145158-d3706e69" / "bag" / "bag_0.mcap"
LIDARS = ("L_F", "L_PL", "L_PR")


def image(height, width, values, big_endian=False, pad=0):
    dtype = ">u2" if big_endian else "<u2"
    rows = [np.asarray(row, dtype=dtype).tobytes() + b"\xAA" * pad for row in values]
    return types.SimpleNamespace(encoding="16UC1", height=height, width=width, step=width * 2 + pad,
                                 is_bigendian=big_endian, data=b"".join(rows))


def cloud(xyz, height, width, point_step=12):
    field = lambda name, offset: types.SimpleNamespace(name=name, offset=offset, datatype=7, count=1)
    data = b"".join(np.asarray(p, "<f4").tobytes() + b"\0" * (point_step - 12) for p in xyz)
    return types.SimpleNamespace(fields=[field("x", 0), field("y", 4), field("z", 8)], height=height, width=width,
                                 point_step=point_step, row_step=width * point_step, is_bigendian=False, data=data)


class HandValues(unittest.TestCase):
    def test_range_cm(self):
        """유효 거리의 센티미터 반올림과 결측값 표현"""
        got = lidar_range.range_cm([10.0, 12.344, 12.346, 0.006, 0.0, 655.34, 655.35, 1000.0, -0.5, math.nan, math.inf])
        self.assertEqual(got.tolist(), [1000, 1234, 1235, 1, 0, 65534, 65535, 65535, 65535, 65535, 65535])

    def test_points_from_range_and_beams(self):
        # Beam (0, 0): direction (0.6, 0.8, 0) at 12.34 m; beam (0, 1): no return; beam (1, 0):
        # straight up at 2.5 m; beam (1, 1): (0, -1, 0) at 0.01 m.
        """광선 방향과 거리로 3차원 위치 복원"""
        beams = lidar_range.beam_table(cloud([(0.6, 0.8, 0), (1, 0, 0), (0, 0, 1), (0, -1, 0)], 2, 2, point_step=16))
        ranges = lidar_range.range_image(image(2, 2, [[1234, 65535], [250, 1]], pad=2))
        p = lidar_range.points(ranges, beams)
        self.assertEqual(p.shape, (2, 2, 3))
        np.testing.assert_allclose(p[0, 0], [7.404, 9.872, 0], atol=1e-5)
        self.assertTrue(np.isnan(p[0, 1]).all())
        np.testing.assert_allclose(p[1, 0], [0, 0, 2.5], atol=1e-6)
        np.testing.assert_allclose(p[1, 1], [0, -0.01, 0], atol=1e-7)

    def test_big_endian_image(self):
        """빅엔디언 거리 영상 해석"""
        self.assertEqual(lidar_range.range_image(image(1, 2, [[258, 65535]], big_endian=True)).tolist(), [[258, 65535]])

    def test_delta_shuffle_round_trip(self):
        """차분 부호화 및 바이트 재배열 후 거리 영상 복원"""
        arr = np.array([[0, 65535, 1000, 65535, 0, 32768], [1234, 1235, 1233, 65535, 25000, 1]], dtype=np.uint16)
        payload = lidar_range.encode_delta_shuffle(arr)
        msg = types.SimpleNamespace(format=f"{lidar_range.COMPRESSED_FORMAT_PREFIX}2x6", data=payload)
        np.testing.assert_array_equal(lidar_range.range_image(msg), arr)

    def test_layouts_must_agree(self):
        """거리 영상과 광선 배열의 크기 불일치 거부"""
        with self.assertRaises(ValueError):
            lidar_range.points(np.zeros((2, 3), np.uint16), np.zeros((3, 2, 3), np.float32))
        wrong = image(1, 1, [[1]]); wrong.encoding = "mono16"
        with self.assertRaises(ValueError):
            lidar_range.range_image(wrong)


@unittest.skipUnless(RECORDING.is_file(), "the 2026-12-07 14:51 sensor recording is absent")
class RealRecording(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from mcap.reader import make_reader
        from mcap_ros2.decoder import DecoderFactory
        cls.frames = {name: [] for name in LIDARS}
        with RECORDING.open("rb") as f:
            reader = make_reader(f, decoder_factories=[DecoderFactory()])
            for _, channel, _, m in reader.iter_decoded_messages(topics=[f"/ets2/lidar/{n}/points" for n in LIDARS]):
                offsets = {fl.name: fl.offset for fl in m.fields}
                raw = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height * m.width, m.point_step)
                xyz = np.stack([raw[:, offsets[k]:offsets[k] + 4].copy().view("<f4").ravel() for k in "xyz"], axis=1)
                rng = raw[:, offsets["range"]:offsets["range"] + 4].copy().view("<f4").ravel()
                cls.frames[channel.topic.split("/")[3]].append((m.height, m.width, xyz, rng))

    def test_rebuilt_points_match_the_recorded_ones(self):
        """기록된 점군 대비 복원 위치 오차가 거리 양자화 범위 안인지 확인"""
        report = []
        for name in LIDARS:
            frames = self.frames[name]
            self.assertGreater(len(frames), 50, name)
            height, width = frames[0][:2]
            beams = np.full((height * width, 3), np.nan, np.float32)
            for _, _, xyz, rng in frames:
                new = np.isfinite(rng) & np.isnan(beams[:, 0])
                beams[new] = xyz[new] / rng[new, None]
            beams = np.nan_to_num(beams).reshape(height, width, 3)
            errors, relative = [], []
            for h, w, xyz, rng in frames:
                self.assertEqual((h, w), (height, width))
                cm = lidar_range.range_cm(rng).reshape(h, w)
                msg = types.SimpleNamespace(format=f"{lidar_range.COMPRESSED_FORMAT_PREFIX}{h}x{w}",
                                            data=lidar_range.encode_delta_shuffle(cm))
                np.testing.assert_array_equal(lidar_range.range_image(msg), cm)
                rebuilt = lidar_range.points(cm, beams).reshape(-1, 3)
                returned = np.isfinite(rng)
                np.testing.assert_array_equal(np.isfinite(rebuilt[:, 0]), returned)
                error = np.linalg.norm(rebuilt[returned] - xyz[returned], axis=1)
                errors.append(error); relative.append(error / rng[returned])
            errors = np.concatenate(errors); relative = np.concatenate(relative)
            p50, p99, top = np.percentile(errors, [50, 99, 100])
            report.append(f"{name}: {errors.size} returns in {len(frames)} frames, error p50 {p50*1000:.2f} mm, "
                          f"p99 {p99*1000:.2f} mm, max {top*1000:.2f} mm, max/range {relative.max():.2e}")
            # Half a centimetre of rounding, and float32 directions times up to 250 m.
            self.assertLessEqual(top, 0.005 + 250 * 1e-6, name)
        print("\n" + "\n".join(report))


if __name__ == "__main__":
    unittest.main()
