"""Lane markings."""

from .geometry import cut, length_of


def dashes(pts, length, gap):
    total, t, out = length_of(pts), gap, []
    while t + length <= total - gap:
        out.append(cut(pts, t, total - t - length))
        t += length + gap
    return out
