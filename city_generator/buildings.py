"""Building placement along streets."""

from collections import defaultdict
import math
from mathutils import Matrix, Vector

from .constants import TAG
from .geometry import add_box
from .scene_utils import profile_width


def hierarchy(obj):
    yield obj
    for child in obj.children:
        yield from hierarchy(child)


def prototypes(collection):
    result = []
    members = set(collection.all_objects)
    for root in sorted(members, key=lambda o: o.name):
        if root.parent in members:
            continue
        base = root.matrix_world.copy()
        base.translation = (0, 0, 0)
        # Turn the building about Z so its own -Y axis is the front, however
        # it is rotated in the source collection. Skipped when that axis points
        # almost straight up or down (Y-up imports), as it cannot face a road.
        y = base.to_3x3() @ Vector((0, 1, 0))
        if y.xy.length > 0.1 * y.length:
            base = Matrix.Rotation(-math.atan2(-y.x, y.y), 4, 'Z') @ base
        shift = base @ root.matrix_world.inverted()
        corners = [shift @ o.matrix_world @ Vector(c)
                   for o in hierarchy(root) if o.type == 'MESH'
                   for c in o.bound_box]
        if not corners:
            continue
        lo = Vector([min(c[i] for c in corners) for i in range(3)])
        hi = Vector([max(c[i] for c in corners) for i in range(3)])
        result.append({"obj": root, "base": base, "lo": lo,
                       "size": hi - lo, "hi": hi})
    return result


def place_instance(proto, pos, yaw, scale, out):
    center = (proto["lo"] + proto["hi"]) * 0.5
    matrix = (Matrix.Translation(pos) @ Matrix.Rotation(yaw, 4, 'Z') @
              Matrix.Scale(scale, 4) @
              Matrix.Translation((-center.x, -center.y, -proto["lo"].z)) @
              proto["base"])
    copies = {}
    for src in hierarchy(proto["obj"]):
        dup = src.copy()          # mesh data stays shared (instanced)
        dup[TAG] = True
        out.objects.link(dup)
        copies[src] = dup
    for src, dup in copies.items():
        if src is proto["obj"]:
            dup.parent = None
            dup.matrix_world = matrix
        else:
            dup.parent = copies[src.parent]
            dup.matrix_parent_inverse = src.matrix_parent_inverse.copy()


class Occupancy:
    """Keeps building footprints (oriented rectangles) from overlapping."""

    def __init__(self, cell):
        self.cell = cell
        self.data = defaultdict(list)

    def try_add(self, rect):
        xs, ys = [p.x for p in rect], [p.y for p in rect]
        keys = [(i, j)
                for i in range(int(min(xs) // self.cell), int(max(xs) // self.cell) + 1)
                for j in range(int(min(ys) // self.cell), int(max(ys) // self.cell) + 1)]
        for k in keys:
            if any(self._overlap(rect, other) for other in self.data.get(k, ())):
                return False
        for k in keys:
            self.data[k].append(rect)
        return True

    @staticmethod
    def _overlap(a, b):
        for r in (a, b):
            for i in range(2):
                e = r[i + 1] - r[i]
                axis = Vector((-e.y, e.x))
                pa = [p.dot(axis) for p in a]
                pb = [p.dot(axis) for p in b]
                if max(pa) <= min(pb) or max(pb) <= min(pa):
                    return False
        return True


def place_buildings(terrain, city, protos, roads, occ, out, s, rng,
                    found_v, found_f):
    street_w = (profile_width(s.street_profile) if s.street_profile
                else s.street_width)
    by_height = sorted(protos, key=lambda p: p["size"].z)
    count = 0
    for a, b in city.edges:
        pa, pb = city.nodes[a], city.nodes[b]
        d = (pb - pa).normalized()
        for side in (1, -1):
            n = Vector((-d.y, d.x)) * side
            t = street_w * 0.5
            while t < (pb - pa).length:
                # taller buildings are more likely near the centre
                near = 1.0 - min(1.0, (pa - city.center).length / city.radius)
                if rng.random() < s.downtown:
                    idx = near * (len(by_height) - 1) + rng.uniform(-1, 1)
                    proto = by_height[max(0, min(len(by_height) - 1, round(idx)))]
                else:
                    proto = rng.choice(protos)
                wx = proto["size"].x * s.building_scale
                wy = proto["size"].y * s.building_scale
                mid = pa + d * (t + wx * 0.5) + n * (
                    street_w * 0.5 + s.setback + wy * 0.5)
                hx, hy = d * (wx * 0.5), n * (wy * 0.5)
                rect = [mid - hx - hy, mid + hx - hy, mid + hx + hy, mid - hx + hy]
                grid = [rect[0].lerp(rect[1], i / 4).lerp(
                    rect[3].lerp(rect[2], i / 4), j / 4)
                    for i in range(5) for j in range(5)]
                zs = [terrain.height(p.x, p.y) for p in grid]
                ok = (None not in zs and city.inside(mid)
                      and max(zs) - min(zs) <= s.max_foundation
                      and not any(roads.hit(p, s.setback * 0.5) for p in grid)
                      and occ.try_add(rect))
                if not ok:
                    t += max(1.0, wx * 0.25)
                    continue
                top, bottom = max(zs), min(zs)
                # local -Y is the front, so local +Y points away from the road
                yaw = math.atan2(-n.x, n.y)
                place_instance(proto, Vector((mid.x, mid.y, top)),
                               yaw + s.front_rotation, s.building_scale, out)
                if top - bottom > 0.05:
                    add_box(found_v, found_f, rect, bottom - 0.3, top)
                count += 1
                t += wx + s.building_gap
    return count
