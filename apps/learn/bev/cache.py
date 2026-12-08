"""Packed C10 grids of a samples.jsonl: build once, read without rasterizing.

    .venv-cuda/Scripts/python -m bev.cache runs/bev/game/20261207-021022-6a40681f [...] --jobs 8

Writes <folder>/bev_cache/grids.bin, offsets.npy and cache.json next to samples.jsonl (skipped when
cache.json names the same samples.jsonl size and bev_version; --force redoes it).

One record per sample line, zlib-compressed:
  bits      the 0/1 planes, np.packbits over [22 input planes (C10 channels without the velocity
            ones)] + [12 frames x (all, heavy_trailer, known)] when the sample has objects_future
  velocity  float16 (vx, vy) only on the occupied cells, frame by frame: for each of the input
            object frames (t, t - 0.5, t - 1.0) and then each target frame, the values at the cells
            where any occupancy channel of that frame is set (in C order). A cell with no object has
            velocity 0 in C10, so nothing is lost but the float16 rounding (2^-11 relative).
read(folder, k) returns (inputs [28, 320, 160], target [12, 4, 320, 160] or None, known or None).
"""
import argparse
import json
import multiprocessing
import os
import pathlib
import struct as binary
import time
import zlib

import numpy as np

from bev import grid as G

VELOCITY = (12, 13, 18, 19, 24, 25)
BINARY = tuple(c for c in range(len(G.CHANNELS)) if c not in VELOCITY)
OBJECT_FRAMES = ((8, 12), (14, 18), (20, 24))     # (first occupancy channel, vx channel) of t, t-0.5, t-1.0
PLANE = G.ROWS * G.COLS
HEADER = binary.Struct("<BI")                     # has target, packed bits length
BINARY_INDEX = np.array(BINARY)
OCC_PLANES = tuple(slice(BINARY.index(occ), BINARY.index(occ) + 4) for occ, _ in OBJECT_FRAMES)
assert all(BINARY[s][0] == occ and BINARY[s][-1] == occ + 3 for s, (occ, _) in zip(OCC_PLANES, OBJECT_FRAMES))


def pack(inputs, target=None, known=None):
    planes = [inputs[list(BINARY)] > 0.5]
    vel = []
    for occ, vx in OBJECT_FRAMES:
        mask = inputs[occ:occ + 4].any(0)
        vel.append(inputs[vx:vx + 2][:, mask].T)
    if target is not None:
        planes.append(np.concatenate([target[:, :2] > 0.5, (known < 0.5)[:, None]], 1).reshape(-1, G.ROWS, G.COLS))
        for k in range(len(target)):
            mask = target[k, 0] > 0.5
            vel.append(target[k, 2:4][:, mask].T)
    bits = np.packbits(np.concatenate(planes).reshape(-1)).tobytes()
    v = np.concatenate(vel).astype(np.float16).tobytes() if vel else b""
    return zlib.compress(HEADER.pack(int(target is not None), len(bits)) + bits + v, 6)


def unpack(blob, dtype=np.float32):
    """The stored values are 0/1 and float16 velocities, so dtype float16 loses nothing."""
    raw = zlib.decompress(blob)
    has_target, n_bits = HEADER.unpack_from(raw)
    bits = np.frombuffer(raw, np.uint8, n_bits, HEADER.size)
    vel = np.frombuffer(raw, np.float16, offset=HEADER.size + n_bits).astype(dtype).reshape(-1, 2)
    n_in = len(BINARY)
    n_planes = n_in + (3 * G.FUTURE_STEPS if has_target else 0)
    planes = np.unpackbits(bits, count=n_planes * PLANE).reshape(n_planes, G.ROWS, G.COLS)
    inputs = np.zeros((len(G.CHANNELS), G.ROWS, G.COLS), dtype)
    inputs[BINARY_INDEX] = planes[:n_in]
    at = 0
    for occ_planes, (_, vx) in zip(OCC_PLANES, OBJECT_FRAMES):
        cells = np.flatnonzero(planes[occ_planes].any(0))
        inputs[vx].flat[cells], inputs[vx + 1].flat[cells] = vel[at:at + len(cells), 0], vel[at:at + len(cells), 1]
        at += len(cells)
    if not has_target:
        return inputs, None, None
    t = planes[n_in:].reshape(G.FUTURE_STEPS, 3, G.ROWS, G.COLS)
    target = np.zeros((G.FUTURE_STEPS, 4, G.ROWS, G.COLS), dtype)
    target[:, :2] = t[:, :2]
    known = 1 - t[:, 2].astype(dtype)
    for k in range(G.FUTURE_STEPS):
        cells = np.flatnonzero(t[k, 0])
        target[k, 2].flat[cells], target[k, 3].flat[cells] = vel[at:at + len(cells), 0], vel[at:at + len(cells), 1]
        at += len(cells)
    return inputs, target, known


def build(folder, force=False):
    folder = pathlib.Path(folder)
    src = folder / "samples.jsonl"
    out = folder / "bev_cache"
    stamp = {"samples_bytes": src.stat().st_size, "bev_version": G.BEV_VERSION}
    info = out / "cache.json"
    if info.exists() and not force:
        old = json.loads(info.read_text(encoding="utf-8"))
        if all(old.get(k) == v for k, v in stamp.items()):
            return f"{folder.name}: up to date"
    out.mkdir(exist_ok=True)
    t0 = time.time()
    offsets, n_raster = [0], 0.0
    tmp = out / f"grids.bin.tmp-{os.getpid()}"
    with open(src, encoding="utf-8") as f, open(tmp, "wb") as w:
        for line in f:
            d = json.loads(line)
            a = time.perf_counter()
            inputs, _ = G.rasterize(d)
            target, known = G.rasterize_target(d) if "objects_future" in d else (None, None)
            n_raster += time.perf_counter() - a
            blob = pack(inputs, target, known)
            w.write(blob)
            offsets.append(offsets[-1] + len(blob))
    tmp.replace(out / "grids.bin")
    np.save(out / "offsets.npy", np.asarray(offsets, np.int64))
    n = len(offsets) - 1
    meta = dict(stamp, samples=n, bytes=offsets[-1], bytes_per_sample=round(offsets[-1] / max(1, n)),
                rasterize_ms_per_sample=round(1000 * n_raster / max(1, n), 1), build_s=round(time.time() - t0, 1))
    info.write_text(json.dumps(meta, indent=1), encoding="utf-8")
    return f"{folder.name}: {n} samples, {offsets[-1] / 1e6:.1f} MB, {meta['bytes_per_sample']} B/sample, " \
           f"{meta['rasterize_ms_per_sample']} ms/sample to rasterize, {meta['build_s']} s"


class Reader:
    """Random access to one folder's cache."""

    def __init__(self, folder):
        out = pathlib.Path(folder) / "bev_cache"
        self.offsets = np.load(out / "offsets.npy")
        self.file = open(out / "grids.bin", "rb")

    def __len__(self):
        return len(self.offsets) - 1

    def __getitem__(self, k):
        self.file.seek(int(self.offsets[k]))
        return unpack(self.file.read(int(self.offsets[k + 1] - self.offsets[k])))


def _job(args):
    try:
        return build(*args)
    except Exception as error:  # noqa: BLE001
        return f"{pathlib.Path(args[0]).name}: FAILED {error!r}"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folders", nargs="+", help="folders with samples.jsonl")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args(argv)
    jobs = [(f, args.force) for f in args.folders]
    with multiprocessing.Pool(max(1, min(args.jobs, len(jobs)))) as pool:
        for line in pool.imap_unordered(_job, jobs):
            print(line, flush=True)


if __name__ == "__main__":
    main()
