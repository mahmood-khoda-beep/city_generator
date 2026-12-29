"""Drapes roads on the ground."""

import math
from mathutils import Vector


def drape(terrain, pts, width, lift, level=False):
    """Curve points [(x, y, z, tilt)]; banked with the ground unless level."""
    out = []
    for i, p in enumerate(pts):
        d = pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]
        d.normalize()
        n = Vector((-d.y, d.x)) * width * 0.5
        zl = terrain.height_or_near(p.x + n.x, p.y + n.y)
        zr = terrain.height_or_near(p.x - n.x, p.y - n.y)
        zc = terrain.height_or_near(p.x, p.y)
        if level:  # highway stays flat across, only climbs and descends
            out.append((p.x, p.y, max(zc, zl, zr) + lift, 0.0))
        else:
            z = max(zc, (zl + zr) * 0.5)
            out.append((p.x, p.y, z + lift, math.atan2(zl - zr, width)))
    return out
