"""Cities from empties: merging and street grids."""

from collections import defaultdict
import math
from mathutils import Vector

from .constants import CITY
from .geometry import seg_dist


def world_scale(empty):
    scale = empty.matrix_world.to_scale()
    return max(abs(scale.x), abs(scale.y)) or 1.0


def get_radius(empty):
    """The city radius is the size of the sphere as seen in the viewport."""
    if not empty.get(CITY):  # made by an older version, not converted yet
        return empty.citygen_radius
    return empty.empty_display_size * world_scale(empty)


def set_radius(empty, radius):
    empty.empty_display_type = 'SPHERE'
    empty.empty_display_size = radius / world_scale(empty)
    empty[CITY] = True


def make_sphere(empty):
    """Turn a plain empty into a city sphere, keeping its stored radius."""
    if not empty.get(CITY):
        set_radius(empty, empty.citygen_radius)


def get_city_empties(terrain_obj):
    return sorted((o for o in terrain_obj.children if o.type == 'EMPTY'
                   and o.visible_get()), key=lambda o: o.name)


def merge_cities(sites, gap):
    """sites: [(Vector2, radius)] -> list of clusters (lists of indices)."""
    parent = list(range(len(sites)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    links = []
    for i, (pi, ri) in enumerate(sites):
        for j in range(i + 1, len(sites)):
            pj, rj = sites[j]
            if (pi - pj).length <= ri + rj + gap:
                links.append((i, j))
                parent[find(i)] = find(j)
    groups = defaultdict(list)
    for i in range(len(sites)):
        groups[find(i)].append(i)
    return [(members, [l for l in links if l[0] in members])
            for members in groups.values()]


class City:
    def __init__(self, sites, members, links, angle, s):
        self.discs = [sites[i] for i in members]
        self.capsules = []
        for i, j in links:
            (a, ra), (b, rb) = sites[i], sites[j]
            self.capsules.append((a, b, max(min(ra, rb) * 0.7, s.block_size)))
        big = max(self.discs, key=lambda d: d[1])
        self.center, self.radius = big[0], big[1]
        self.u = Vector((math.cos(angle), math.sin(angle)))
        self.v = Vector((-self.u.y, self.u.x))
        self.nodes = {}   # (i, j) -> Vector2
        self.edges = []   # ((i, j), (i, j))

    def inside(self, p, margin=0.0):
        return (any((p - c).length <= r + margin for c, r in self.discs) or
                any(seg_dist(p, a, b) <= r + margin
                    for a, b, r in self.capsules))

    def build_grid(self, terrain, s):
        step = s.block_size
        pts = []
        for c, r in self.discs:
            pts += [c + Vector((dx, dy)) for dx in (-r, r) for dy in (-r, r)]
        uu = [(p - self.center).dot(self.u) for p in pts]
        vv = [(p - self.center).dot(self.v) for p in pts]
        w = s.street_width * 0.5
        nodes = {}
        for i in range(math.floor(min(uu) / step), math.ceil(max(uu) / step) + 1):
            for j in range(math.floor(min(vv) / step), math.ceil(max(vv) / step) + 1):
                p = self.center + self.u * (i * step) + self.v * (j * step)
                if not self.inside(p):
                    continue
                if all(terrain.height(p.x + dx, p.y + dy) is not None
                       for dx in (-w, w) for dy in (-w, w)):
                    nodes[(i, j)] = p
        adj = defaultdict(list)
        limit = math.tan(s.max_slope)
        for key, p in nodes.items():
            for other in ((key[0] + 1, key[1]), (key[0], key[1] + 1)):
                if other not in nodes:
                    continue
                q = nodes[other]
                zs = [terrain.height(*p.lerp(q, t / 6)) for t in range(7)]
                if None in zs:
                    continue
                if max(abs(a - b) for a, b in zip(zs, zs[1:])) > limit * step / 6:
                    continue  # too steep for a street
                adj[key].append(other)
                adj[other].append(key)
        # keep only the largest connected street network
        seen, best = set(), []
        for start in adj:
            if start in seen:
                continue
            comp, stack = [], [start]
            seen.add(start)
            while stack:
                n = stack.pop()
                comp.append(n)
                for m in adj[n]:
                    if m not in seen:
                        seen.add(m)
                        stack.append(m)
            if len(comp) > len(best):
                best = comp
        keep = set(best)
        self.nodes = {k: nodes[k] for k in best}
        self.edges = [(a, b) for a in best for b in adj[a] if a < b and b in keep]
