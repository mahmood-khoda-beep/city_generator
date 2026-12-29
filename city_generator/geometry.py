"""2D math: distances, polylines, polygons, spatial hash."""

from collections import defaultdict
import math
from mathutils import Vector


def closest(p, a, b):
    """Point on segment a-b nearest to p."""
    ab = b - a
    ll = ab.length_squared
    t = 0.0 if ll == 0 else max(0.0, min(1.0, (p - a).dot(ab) / ll))
    return a + ab * t


def seg_dist(p, a, b):
    return (p - closest(p, a, b)).length


class SegmentIndex:
    """Spatial hash of road centre lines, for fast distance tests."""

    def __init__(self, cell):
        self.cell = cell
        self.data = defaultdict(list)

    def _keys(self, x0, y0, x1, y1):
        c = self.cell
        for i in range(math.floor(x0 / c), math.floor(x1 / c) + 1):
            for j in range(math.floor(y0 / c), math.floor(y1 / c) + 1):
                yield i, j

    def add(self, a, b, half):
        item = (a, b, half)
        for k in self._keys(min(a.x, b.x) - half, min(a.y, b.y) - half,
                            max(a.x, b.x) + half, max(a.y, b.y) + half):
            self.data[k].append(item)

    def hit(self, p, extra=0.0):
        """True if p is within (road half width + extra) of any road."""
        r = self.cell + extra
        for k in self._keys(p.x - r, p.y - r, p.x + r, p.y + r):
            for a, b, half in self.data.get(k, ()):
                if seg_dist(p, a, b) <= half + extra:
                    return True
        return False


def resample(pts, step):
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        n = max(1, math.ceil((b - a).length / step))
        out += [a.lerp(b, i / n) for i in range(1, n + 1)]
    return out


def respace(pts, step, corner=math.radians(35)):
    """Evenly spaced points about `step` apart, keeping ends and sharp corners."""
    out, start = [pts[0]], 0
    for k in range(1, len(pts)):
        if k < len(pts) - 1 and (pts[k] - pts[k - 1]).xy.angle(
                (pts[k + 1] - pts[k]).xy, 0.0) <= corner:
            continue
        run = pts[start:k + 1]
        total = length_of(run)
        n = max(1, math.ceil(total / step - 0.01))
        out += [point_at(run, total * i / n)[0] for i in range(1, n)]
        out.append(pts[k])
        start = k
    return out


def length_of(pts):
    return sum((b - a).length for a, b in zip(pts, pts[1:]))


def point_at(pts, dist):
    """(point, unit direction, segment index) at a distance along a polyline."""
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        seg = (b - a).length
        if seg > 0 and (dist <= seg or i == len(pts) - 2):
            return a.lerp(b, min(1.0, dist / seg)), (b - a) / seg, i
        dist -= seg
    return pts[-1], Vector((1, 0)), max(0, len(pts) - 2)


def cut(pts, start, end):
    """The part of a polyline left after trimming both ends."""
    total = length_of(pts)
    a, _, i = point_at(pts, start)
    b, _, j = point_at(pts, total - end)
    out = [a] + pts[i + 1:j + 1] + [b]
    return [p for k, p in enumerate(out) if k == 0 or (p - out[k - 1]).length > 0.05]


def inside_polygon(p, poly):
    inside = False
    for a, b in zip(poly, poly[1:] + poly[:1]):
        if (a.y > p.y) != (b.y > p.y):
            if p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x):
                inside = not inside
    return inside


def polys_distance(p, polys):
    """0 inside any polygon, else the distance to the nearest edge."""
    best = float('inf')
    for poly in polys:
        if inside_polygon(p, poly):
            return 0.0
        for a, b in zip(poly, poly[1:] + poly[:1]):
            best = min(best, seg_dist(p, a, b))
    return best


def strip_quads(pts, width, step):
    fine = resample(pts, step)
    half = width * 0.5
    sides = []
    for i, p in enumerate(fine):
        d = fine[min(i + 1, len(fine) - 1)] - fine[max(i - 1, 0)]
        d.normalize()
        n = Vector((-d.y, d.x)) * half
        sides.append((p + n, p - n))
    return [[sides[i][1], sides[i + 1][1], sides[i + 1][0], sides[i][0]]
            for i in range(len(sides) - 1)]


def add_box(verts, faces, rect, z0, z1):
    k = len(verts)
    verts += [Vector((p.x, p.y, z)) for z in (z0, z1) for p in rect]
    faces += [(k + 4, k + 5, k + 6, k + 7)]
    faces += [(k + i, k + (i + 1) % 4, k + (i + 1) % 4 + 4, k + i + 4)
              for i in range(4)]
