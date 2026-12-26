"""Batched midpoint integration for the two articulation angles during CUDA inference."""
import triton
import triton.language as tl


@triton.jit
def _rates(w, h, h2, c1, l1, c2, l2):
    c, s = tl.cos(h), tl.sin(h)
    w1 = tl.div_rn(s - c1 * w * c, l1)
    v1 = c + c1 * w * s
    w2 = tl.div_rn(v1 * tl.sin(h2) - c2 * w1 * tl.cos(h2), l2)
    return w - w1, w1 - w2


@triton.jit
def _integrate(W, DS, H, H2, C1, L1, C2, L2, OUT, n, steps: tl.constexpr):
    i = tl.program_id(0) * 32 + tl.arange(0, 32)
    mask = i < n
    h = tl.load(H + i, mask, 0.)
    h2 = tl.load(H2 + i, mask, 0.)
    c1 = tl.load(C1 + i, mask, 0.)
    l1 = tl.load(L1 + i, mask, 1.)
    c2 = tl.load(C2 + i, mask, 0.)
    l2 = tl.load(L2 + i, mask, 1.)
    for j in range(steps):
        k = i * steps + j
        w = tl.load(W + k, mask, 0.)
        ds = tl.load(DS + k, mask, 0.)
        dh, dh2 = _rates(w, h, h2, c1, l1, c2, l2)
        dh, dh2 = _rates(w, h + dh * ds * .5, h2 + dh2 * ds * .5, c1, l1, c2, l2)
        h += dh * ds
        h2 += dh2 * ds
        tl.store(OUT + 2 * k, h, mask)
        tl.store(OUT + 2 * k + 1, h2, mask)


def integrate(w, ds, h, h2, c1, l1, c2, l2):
    n, steps = w.shape
    angles = w.new_empty((n, steps, 2))
    args = [x.contiguous() for x in (w, ds, h, h2, c1, l1, c2, l2)]
    _integrate[(triton.cdiv(n, 32),)](*args, angles, n, steps, num_warps=1, enable_fp_fusion=False)
    return angles
