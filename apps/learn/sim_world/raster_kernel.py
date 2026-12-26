"""road.build_raster on CUDA in two Triton kernels over buffers kept from one scene to the next.

  scatter  one program per (hypothesis, frame) and block of cell offsets: the box test of road.build_raster, the
           hit as a bit per frame in per-cell words (exact, and for crossing hypotheses the margin's source)
  frames   one program per block of cells: occ[t] = the exact bit | (any crossing bit within the margin window
           of t) << 1, and the first exact frame

The box test repeats road.build_raster's float32 operations in the same order with FMA contraction off, so the
cells are the same as the torch path's.
"""
from __future__ import annotations

import math

import numpy as np
import torch
import triton
import triton.language as tl

WORDS = tl.constexpr(3)         # 32 frames per word
FRAMES_MAX = 32 * WORDS.value
SCATTER_BLOCK = 256
FRAMES_BLOCK = 512


@triton.jit
def _scatter(cen_ptr, cs_ptr, hl_ptr, hw_ptr, cross_ptr, bits_ptr, n_f, reach, side, x0, y0, cell, w, h, plane,
             BLOCK: tl.constexpr):
    hf = tl.program_id(0)
    hyp = hf // n_f
    f = hf % n_f
    cx = tl.load(cen_ptr + 2 * hf)
    cy = tl.load(cen_ptr + 2 * hf + 1)
    ca = tl.load(cs_ptr + 2 * hf)
    sa = tl.load(cs_ptr + 2 * hf + 1)
    hl = tl.load(hl_ptr + hyp)
    hw = tl.load(hw_ptr + hyp)
    crossing = tl.load(cross_ptr + hyp) > 0.5
    r = tl.program_id(1) * BLOCK + tl.arange(0, BLOCK)
    ix = tl.floor((cx - x0) / cell).to(tl.int32) + (r % side - reach)
    iy = tl.floor((cy - y0) / cell).to(tl.int32) + (r // side - reach)
    px = ((ix.to(tl.float32) + 0.5) * cell + x0) - cx
    py = ((iy.to(tl.float32) + 0.5) * cell + y0) - cy
    along = px * ca + py * sa
    across = -px * sa + py * ca
    inside = ((r < side * side) & (tl.abs(along) <= hl) & (tl.abs(across) <= hw)
              & (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h))
    at = iy * w + ix
    bit = (1 << (f % 32)).to(tl.int32)
    word = f // 32
    tl.atomic_or(bits_ptr + word * plane + at, bit, mask=inside, sem="relaxed")
    tl.atomic_or(bits_ptr + (WORDS + word) * plane + at, bit, mask=inside & crossing, sem="relaxed")


@triton.jit
def _frames(bits_ptr, masks_ptr, occ_ptr, first_ptr, n_f, plane, never, BLOCK: tl.constexpr):
    c = tl.program_id(0) * BLOCK + tl.arange(0, BLOCK)
    ok = c < plane
    e0 = tl.load(bits_ptr + c, mask=ok, other=0)
    e1 = tl.load(bits_ptr + plane + c, mask=ok, other=0)
    e2 = tl.load(bits_ptr + 2 * plane + c, mask=ok, other=0)
    x0 = tl.load(bits_ptr + 3 * plane + c, mask=ok, other=0)
    x1 = tl.load(bits_ptr + 4 * plane + c, mask=ok, other=0)
    x2 = tl.load(bits_ptr + 5 * plane + c, mask=ok, other=0)
    first = tl.full([BLOCK], never, tl.int32)
    for t in range(n_f):
        word = t // 32
        e = tl.where(word == 0, e0, tl.where(word == 1, e1, e2))
        hit = (e >> (t % 32)) & 1
        m0 = tl.load(masks_ptr + 3 * t)
        m1 = tl.load(masks_ptr + 3 * t + 1)
        m2 = tl.load(masks_ptr + 3 * t + 2)
        near = ((x0 & m0) | (x1 & m1) | (x2 & m2)) != 0
        tl.store(occ_ptr + t * plane + c, (hit | (near.to(tl.int32) << 1)).to(tl.uint8), mask=ok)
        first = tl.where((hit != 0) & (first == never), t, first)
    tl.store(first_ptr + c, first.to(tl.int16), mask=ok)


def window_masks(n_f: int, half_w: np.ndarray) -> np.ndarray:
    """Per frame t the frames [t - half_w[t], t + half_w[t]] within [0, n_f) as WORDS int32 bit words [n_f, WORDS]."""
    out = np.zeros((n_f, WORDS.value), dtype=np.int64)
    for t in range(n_f):
        lo, hi = max(0, t - int(half_w[t])), min(n_f - 1, t + int(half_w[t]))
        bits = ((1 << (hi + 1)) - 1) ^ ((1 << lo) - 1)
        for j in range(WORDS.value):
            word = (bits >> (32 * j)) & 0xFFFFFFFF
            out[t, j] = word - (1 << 32) if word >= 1 << 31 else word
    return out.astype(np.int32)


class RasterBuffers:
    """The raster's device memory for one (frames, height, width): the bit words, occ and first (the Raster the
    last build returned is overwritten by the next build), the window masks per dt, the empty raster."""

    def __init__(self, device, n_f: int, h: int, w: int, never: int):
        self.key = (n_f, h, w)
        self.bits = torch.zeros((2 * WORDS.value, h * w), dtype=torch.int32, device=device)
        self.occ = torch.empty((n_f, h, w), dtype=torch.uint8, device=device)
        self.first = torch.empty((h, w), dtype=torch.int16, device=device)
        self.empty_occ = torch.zeros((1, h, w), dtype=torch.uint8, device=device)
        self.empty_first = torch.full((h, w), never, dtype=torch.int16, device=device)
        self.masks = {}
        self.device = device

    def window(self, dt: float, half_w: np.ndarray):
        key = round(dt, 9)
        if key not in self.masks:
            self.masks[key] = torch.as_tensor(window_masks(self.key[0], half_w), device=self.device)
        return self.masks[key]


def build(buf: RasterBuffers, c, cs, hl, hw, crossing, half_w, dt, reach, x0, y0, cell, never):
    """occ [n_f, h, w] and first [h, w] in buf for hypotheses c [H * n_f * 2], cs [H * n_f * 2] (cos, sin of the yaw),
    hl, hw, crossing [H] (float32, crossing > 0.5)."""
    n_f, h, w = buf.key
    n_h = hl.shape[0]
    side = 2 * reach + 1
    plane = h * w
    buf.bits.zero_()
    _scatter[(n_h * n_f, math.ceil(side * side / SCATTER_BLOCK))](
        c, cs, hl, hw, crossing, buf.bits, n_f, reach, side, float(x0), float(y0), float(cell), w, h, plane,
        BLOCK=SCATTER_BLOCK, enable_fp_fusion=False)
    _frames[(math.ceil(plane / FRAMES_BLOCK),)](buf.bits, buf.window(dt, half_w), buf.occ, buf.first, n_f, plane, never,
                                                BLOCK=FRAMES_BLOCK)
    return buf.occ, buf.first
