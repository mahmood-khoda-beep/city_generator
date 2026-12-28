bl_info = {
    "name": "Terrain City Generator",
    "author": "Claude",
    "version": (4, 3, 0),
    "blender": (3, 6, 0),
    "location": "3D View > Sidebar (N) > City",
    "description": "Cities from empties on a terrain, merged when close, linked by highways",
    "category": "Object",
}

import heapq
import math
import random
from collections import defaultdict

import bmesh
import bpy
from bpy.app.handlers import persistent
from bpy.props import (BoolProperty, FloatProperty, IntProperty,
                       PointerProperty)
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import (delaunay_2d_cdt, interpolate_bezier,
                                intersect_line_line_2d)

OUTPUT_NAME = "CityGen Output"
PROFILES_NAME = "CityGen Profiles"
TAG = "citygen"
EPS = 1e-4
_state = {"signature": None, "busy": False, "ends": []}


# ---------------------------------------------------------------- terrain
class Terrain:
    """World space triangle copy of a surface, for height lookups."""

    def __init__(self, verts, tris, edges):
        self.verts, self.tris, self.edges = verts, tris, list(edges)
        # triangulation diagonals are needed so roads match the surface exactly
        known = {tuple(sorted(e)) for e in self.edges}
        for t in tris:
            for k in range(3):
                e = tuple(sorted((t[k], t[(k + 1) % 3])))
                if e not in known:
                    known.add(e)
                    self.edges.append(e)
        self.bvh = BVHTree.FromPolygons(self.verts, self.tris)
        xs, ys, zs = zip(*self.verts)
        self.min = Vector((min(xs), min(ys), min(zs)))
        self.max = Vector((max(xs), max(ys), max(zs)))

    @classmethod
    def from_object(cls, obj, depsgraph):
        """Evaluated object, modifiers included."""
        ev = obj.evaluated_get(depsgraph)
        me = ev.to_mesh()
        mw = ev.matrix_world
        verts = [mw @ v.co for v in me.vertices]
        me.calc_loop_triangles()
        tris = [tuple(t.vertices) for t in me.loop_triangles]
        edges = [tuple(e.vertices) for e in me.edges]
        ev.to_mesh_clear()
        if not tris:
            raise ValueError("Terrain has no faces")
        return cls(verts, tris, edges)

    def height(self, x, y):
        hit = self.bvh.ray_cast(Vector((x, y, self.max.z + 10.0)),
                                Vector((0, 0, -1)))
        return None if hit[0] is None else hit[0].z

    def height_or_near(self, x, y):
        z = self.height(x, y)
        if z is None:
            near = self.bvh.find_nearest(Vector((x, y, self.max.z)))
            z = near[0].z if near[0] is not None else 0.0
        return z


# ---------------------------------------------------------------- helpers
def seg_dist(p, a, b):
    ab = b - a
    ll = ab.length_squared
    t = 0.0 if ll == 0 else max(0.0, min(1.0, (p - a).dot(ab) / ll))
    return (p - (a + ab * t)).length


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


# ---------------------------------------------------------------- cities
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


# ---------------------------------------------------------------- highways
def astar(terrain, cities, start, goal, s):
    """Cheapest route over the terrain: avoids steep ground and city blocks."""
    lo, hi = terrain.min, terrain.max
    size = max(hi.x - lo.x, hi.y - lo.y)
    cell = max(s.highway_width * 1.5, size / 160)
    nx = max(1, int((hi.x - lo.x) / cell))
    ny = max(1, int((hi.y - lo.y) / cell))
    cx, cy = (hi.x - lo.x) / nx, (hi.y - lo.y) / ny

    def pos(n):
        return Vector((lo.x + (n[0] + 0.5) * cx, lo.y + (n[1] + 0.5) * cy))

    def node(p):
        return (min(nx - 1, max(0, int((p.x - lo.x) / cx))),
                min(ny - 1, max(0, int((p.y - lo.y) / cy))))

    cache = {}

    def info(n):
        if n not in cache:
            p = pos(n)
            town = any(c.inside(p, s.highway_width) for c in cities)
            cache[n] = (terrain.height_or_near(p.x, p.y), town)
        return cache[n]

    a, b = node(start), node(goal)
    queue, cost, came = [(0.0, a)], {a: 0.0}, {}
    while queue:
        _, n = heapq.heappop(queue)
        if n == b:
            break
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            m = (n[0] + dx, n[1] + dy)
            if not (0 <= m[0] < nx and 0 <= m[1] < ny):
                continue
            d = math.hypot(dx * cx, dy * cy)
            z0, _t = info(n)
            z1, town = info(m)
            slope = abs(z1 - z0) / d
            step = d * (1.0 + s.slope_avoidance * slope * slope * 40.0)
            if town:
                step *= 6.0
            new = cost[n] + step
            if new < cost.get(m, float('inf')):
                cost[m] = new
                came[m] = n
                heapq.heappush(queue, (new + (pos(m) - pos(b)).length, m))
    path = [b]
    while path[-1] in came:
        path.append(came[path[-1]])
    path.reverse()
    pts = [start] + [pos(n) for n in path[1:-1]] + [goal]
    # smooth the grid staircase
    for _ in range(12):
        pts = [pts[0]] + [(pts[i - 1] + pts[i] * 2 + pts[i + 1]) / 4
                          for i in range(1, len(pts) - 1)] + [pts[-1]]
    return pts


def highway_links(cities, extra):
    """Spanning tree (every city reachable) plus a few shortcut links."""
    pairs = sorted(((a.center - b.center).length, i, j)
                   for i, a in enumerate(cities)
                   for j, b in enumerate(cities) if i < j)
    parent = list(range(len(cities)))

    def find(i):
        while parent[i] != i:
            i = parent[i]
        return i

    tree, rest = [], []
    for _, i, j in pairs:
        if find(i) != find(j):
            parent[find(i)] = find(j)
            tree.append((i, j))
        else:
            rest.append((i, j))
    return tree + rest[:extra]


# ---------------------------------------------------------------- road network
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


def split_at_crossings(lines, cell=30.0, tol=0.3):
    """lines: [(points, width, kind)] -> graph {nodes}, {edge: (width, kind)}."""
    segs = [(li, si, a, b) for li, line in enumerate(lines)
            for si, (a, b) in enumerate(zip(line[0], line[0][1:]))]
    grid = defaultdict(list)
    for k, (_, _, a, b) in enumerate(segs):
        for i in range(math.floor((min(a.x, b.x) - tol) / cell),
                       math.floor((max(a.x, b.x) + tol) / cell) + 1):
            for j in range(math.floor((min(a.y, b.y) - tol) / cell),
                           math.floor((max(a.y, b.y) + tol) / cell) + 1):
                grid[(i, j)].append(k)
    splits = defaultdict(list)
    for k, l in {(k, l) for ids in grid.values()
                 for k in ids for l in ids if k < l}:
        a, b, c, d = segs[k][2], segs[k][3], segs[l][2], segs[l][3]
        hit = intersect_line_line_2d(a, b, c, d)
        if hit is not None:
            splits[k].append(hit.copy())
            splits[l].append(hit.copy())
        # end of one road touching the side of another (T junction)
        for point, other, u, v in ((a, l, c, d), (b, l, c, d),
                                   (c, k, a, b), (d, k, a, b)):
            if seg_dist(point, u, v) <= tol:
                splits[other].append(point)

    nodes, lookup, edges = [], defaultdict(list), {}

    def node(p):
        key = (math.floor(p.x / tol), math.floor(p.y / tol))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for n in lookup[(key[0] + dx, key[1] + dy)]:
                    if (nodes[n] - p).length <= tol:
                        return n
        lookup[key].append(len(nodes))
        nodes.append(p.copy())
        return len(nodes) - 1

    for k, (li, _, a, b) in enumerate(segs):
        width, kind = lines[li][1], lines[li][2]
        ids = [node(p) for p in
               sorted([a, b] + splits[k], key=lambda p: (p - a).dot(b - a))]
        for u, v in zip(ids, ids[1:]):
            if u != v:
                key = (min(u, v), max(u, v))
                if key not in edges or width > edges[key][0]:
                    edges[key] = (width, kind)
    return nodes, edges


def make_chains(nodes, edges):
    """Join graph edges into roads that run from junction to junction."""
    adj = defaultdict(list)
    for (u, v) in edges:
        adj[u].append(v)
        adj[v].append(u)

    def info(u, v):
        return edges[(min(u, v), max(u, v))]

    stops = set()
    for n, near in adj.items():
        if len(near) != 2:
            stops.add(n)
            continue
        a, b = near
        turn = (nodes[n] - nodes[a]).angle(nodes[b] - nodes[n], 0.0)
        if turn > math.radians(35) or info(n, a) != info(n, b):
            stops.add(n)
    used, chains = set(), []
    for start in list(stops) + list(adj):
        for nxt in adj[start]:
            if (min(start, nxt), max(start, nxt)) in used:
                continue
            path = [start, nxt]
            used.add((min(start, nxt), max(start, nxt)))
            while path[-1] not in stops and path[-1] != start:
                u, v = path[-2], path[-1]
                w = adj[v][0] if adj[v][0] != u else adj[v][1]
                used.add((min(v, w), max(v, w)))
                path.append(w)
            width, kind = info(start, nxt)
            chains.append({"ends": (path[0], path[-1]), "width": width,
                           "kind": kind, "pts": [nodes[n] for n in path]})
    junctions = {n for n in stops if len(adj[n]) > 1}
    return chains, junctions


def solve_junctions(chains, junctions, radius):
    """
    Decide how far each road stops short of its junction. Junctions too close
    to fit a road between them are merged into one.
    """
    parent = {n: n for n in junctions}

    def find(n):
        while parent[n] != n:
            parent[n] = parent[parent[n]]
            n = parent[n]
        return n

    while True:
        arms = defaultdict(list)
        for ci, c in enumerate(chains):
            a, b = c["ends"]
            total = length_of(c["pts"])
            if (a in parent and b in parent and find(a) == find(b)
                    and total < 6 * c["width"] + 2 * radius):
                continue  # lies inside one junction
            for end, n in enumerate((a, b)):
                if n in parent:
                    pts = c["pts"] if end == 0 else c["pts"][::-1]
                    d = point_at(pts, min(total, c["width"] + radius))[0] - pts[0]
                    arms[find(n)].append({"chain": ci, "end": end, "w": c["width"],
                                          "angle": math.atan2(d.y, d.x), "trim": 0.0})
        trims = {}
        for group in arms.values():
            if len(group) < 2:
                continue
            group.sort(key=lambda m: m["angle"])
            for i, m in enumerate(group):
                o = group[(i + 1) % len(group)]
                theta = (o["angle"] - m["angle"]) % (2 * math.pi)
                m["trim"] = max(m["trim"], m["w"] * 0.5)
                if theta >= math.radians(170):
                    continue
                theta = max(theta, math.radians(25))
                corner = radius / math.tan(theta / 2)
                for x, y in ((m, o), (o, m)):
                    need = ((y["w"] + x["w"] * math.cos(theta))
                            / (2 * math.sin(theta)) + corner)
                    x["trim"] = max(x["trim"], min(need, 3 * max(x["w"], y["w"])))
            for m in group:
                trims[(m["chain"], m["end"])] = m["trim"]
        merged = False
        for ci, c in enumerate(chains):
            a, b = c["ends"]
            if a in parent and b in parent and find(a) != find(b):
                need = trims.get((ci, 0), 0) + trims.get((ci, 1), 0)
                if length_of(c["pts"]) < need + 1.0:
                    parent[find(a)] = find(b)
                    merged = True
        if not merged:
            break

    roads, inner = [], []
    for ci, c in enumerate(chains):
        a, b = c["ends"]
        total = length_of(c["pts"])
        if (a in parent and b in parent and find(a) == find(b)
                and total < 6 * c["width"] + 2 * radius):
            inner.append((find(a), c))
            continue
        t0, t1 = trims.get((ci, 0), 0.0), trims.get((ci, 1), 0.0)
        if total - t0 - t1 < 1.0:
            continue  # stub shorter than the junction
        c["trimmed"] = cut(c["pts"], t0, t1)
        roads.append(c)

    mouths = defaultdict(list)
    for c in roads:
        for end, n in enumerate(c["ends"]):
            if n not in parent:
                continue
            pts = c["trimmed"] if end == 0 else c["trimmed"][::-1]
            d = (pts[1] - pts[0]).normalized()
            side = Vector((-d.y, d.x)) * c["width"] * 0.5
            full = c["pts"] if end == 0 else c["pts"][::-1]
            trim = trims.get((chains.index(c), end), 0.0)
            stub = (cut(full, 0.0, length_of(full) - trim)
                    if trim > 0.1 else [])
            mouths[find(n)].append({"p": pts[0], "d": d, "l": pts[0] + side,
                                    "r": pts[0] - side, "stub": stub,
                                    "w": c["width"]})
    return roads, inner, mouths


def corner_curve(a, da, b, db, steps=10):
    """Rounded kerb from mouth point a to mouth point b."""
    control = (a + b) * 0.5
    cross = da.x * db.y - da.y * db.x
    if abs(cross) > 0.1:
        t = ((b.x - a.x) * db.y - (b.y - a.y) * db.x) / cross
        u = ((b.x - a.x) * da.y - (b.y - a.y) * da.x) / cross
        if t < 0 and u < 0:  # both roads extend back to the same corner
            control = a + da * t
    return [a.lerp(control, i / steps).lerp(control.lerp(b, i / steps), i / steps)
            for i in range(steps + 1)]


def junction_shapes(mouths, inner):
    """Per junction: the polygons whose union is its surface."""
    shapes = []
    for root, group in mouths.items():
        if len(group) < 2:
            continue
        mid = sum((m["p"] for m in group), Vector((0, 0))) / len(group)
        group.sort(key=lambda m: math.atan2(m["p"].y - mid.y, m["p"].x - mid.x))
        outline = []
        for i, m in enumerate(group):
            o = group[(i + 1) % len(group)]
            curve = corner_curve(m["l"], m["d"], o["r"], o["d"])
            outline += [m["r"]] + curve[:-1]
        polys = [outline]
        for m in group:  # guarantees that every road end is connected
            if len(m["stub"]) > 1:
                polys += strip_quads(m["stub"], m["w"], 5.0)
        for key, c in inner:
            if key == root:
                polys += strip_quads(c["pts"], c["width"], 5.0)
        shapes.append({"polys": polys, "mouths": group, "z": 0.0})
    return shapes


def kerb_lines(verts, tris, shapes):
    """Trace the outer edge of the junction surfaces, leaving road ends open."""
    count = defaultdict(int)
    for t in tris:
        for k in range(3):
            count[tuple(sorted((t[k], t[(k + 1) % 3])))] += 1
    ends = SegmentIndex(20.0)
    for shape in shapes:
        for m in shape["mouths"]:
            ends.add(m["l"], m["r"], 0.3)
    adj = defaultdict(set)
    for (a, b), n in count.items():
        if n == 1 and not ends.hit((verts[a].xy + verts[b].xy) / 2):
            adj[a].add(b)
            adj[b].add(a)
    lines = []
    while adj:
        start = next((v for v in adj if len(adj[v]) == 1), next(iter(adj)))
        path = [start]
        while adj.get(path[-1]):
            a = path[-1]
            b = adj[a].pop()
            adj[b].discard(a)
            if not adj[a]:
                del adj[a]
            if not adj[b]:
                del adj[b]
            path.append(b)
        if len(path) > 1:
            lines.append([verts[i] for i in path])
    return lines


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


# ---------------------------------------------------------------- highway grading
def highway_profile_heights(terrain, nodes, edges, shapes, s, spacing=4.0):
    """
    Split highway edges into short pieces and give every point a height: the
    ground level, smoothed along the road and limited to the maximum grade.
    Works on the whole network, so highways meeting at a junction agree.
    """
    nodes = list(nodes)
    out, pieces = {}, []
    for (u, v), (width, kind) in edges.items():
        if kind != 1:
            out[(u, v)] = (width, kind)
            continue
        a, b = nodes[u], nodes[v]
        n = max(1, math.ceil((b - a).length / spacing))
        ids = [u]
        for k in range(1, n):
            ids.append(len(nodes))
            nodes.append(a.lerp(b, k / n))
        ids.append(v)
        for p, q in zip(ids, ids[1:]):
            out[(min(p, q), max(p, q))] = (width, kind)
            pieces.append((p, q, width))

    near = defaultdict(list)
    for p, q, _w in pieces:
        d = max(0.1, (nodes[p] - nodes[q]).length)
        near[p].append((q, d))
        near[q].append((p, d))
    # where a highway reaches a street it must meet the existing ground
    fixed = {n for (u, v), (_w, kind) in edges.items() if kind == 0
             for n in (u, v)}
    z = {n: terrain.height_or_near(nodes[n].x, nodes[n].y) for n in near}

    # highway points on one junction base all share that base's height
    groups = []
    for shape in shapes:
        members = [n for n in near
                   if polys_distance(nodes[n], shape["polys"]) < 2.0]
        if not members:
            continue
        if any(n in fixed for n in members):  # streets there: stay on ground
            for n in members:
                z[n] = shape["z"]
            fixed.update(members)
        groups.append((shape, members))

    def level():
        for _shape, members in groups:
            mean = sum(z[n] for n in members) / len(members)
            for n in members:
                z[n] = mean

    for _ in range(int((s.highway_smoothing / spacing) ** 2) + 1):
        new = {}
        for n, links in near.items():
            if n in fixed or len(links) < 2:
                new[n] = z[n]
                continue
            total = sum(1 / d for _, d in links)
            mean = sum(z[m] / d for m, d in links) / total
            new[n] = (z[n] + mean) * 0.5
        z = new
        level()

    grade = s.highway_grade / 100.0
    together = {n: i for i, (_s, members) in enumerate(groups) for n in members}
    for _ in range(400):
        level()
        worst = 0.0
        for p, q, _w in pieces:
            d = max(0.1, (nodes[p] - nodes[q]).length)
            excess = abs(z[q] - z[p]) - grade * d
            if (excess <= 0.001 or (p in fixed and q in fixed) or
                    together.get(p, -1) == together.get(q, -2)):
                continue
            step = math.copysign(excess, z[q] - z[p])
            share = 0.0 if p in fixed else 1.0 if q in fixed else 0.5
            z[p] += step * share
            z[q] -= step * (1.0 - share)
            worst = max(worst, excess)
        if worst < 0.01:
            break
    level()
    for shape, members in groups:
        shape["z"] = z[members[0]]
    steepest = max((abs(z[p] - z[q]) / max(0.1, (nodes[p] - nodes[q]).length)
                    for p, q, _w in pieces), default=0.0)
    segments = [(nodes[p], nodes[q], z[p], z[q], w) for p, q, w in pieces]
    return nodes, out, segments, z, steepest


def flatten_terrain(terrain, segments, shapes, blend, width):
    """
    Cut and fill. segments: (a, b, za, zb, width) of highways; shapes: the
    junctions, each a level base. Returns a new Terrain, finer near both.
    """
    widest = max([w for *_, w in segments] + [width])
    cell_size = widest * 0.25
    margin = cell_size * 1.2
    pad_blend = min(blend, 10.0)  # junctions are close together in cities
    reach = widest * 0.5 + margin + blend
    cell = max(reach, 20.0)
    road_grid, pad_grid = defaultdict(list), defaultdict(list)

    def register(grid, item, x0, y0, x1, y1, pad):
        for i in range(math.floor((x0 - pad) / cell),
                       math.floor((x1 + pad) / cell) + 1):
            for j in range(math.floor((y0 - pad) / cell),
                           math.floor((y1 + pad) / cell) + 1):
                grid[(i, j)].append(item)

    for a, b, za, zb, w in segments:
        register(road_grid, (a, b, za, zb, w * 0.5 + margin), min(a.x, b.x),
                 min(a.y, b.y), max(a.x, b.x), max(a.y, b.y), reach)
    for shape in shapes:
        pts = [p for poly in shape["polys"] for p in poly]
        box = (min(p.x for p in pts), min(p.y for p in pts),
               max(p.x for p in pts), max(p.y for p in pts))
        register(pad_grid, (box, shape), *box, margin + pad_blend)

    def smooth(x):
        x = max(0.0, min(1.0, x))
        return x * x * (3 - 2 * x)

    def influence(p):
        """(weight, target height) near junction bases and highways."""
        key = (math.floor(p.x / cell), math.floor(p.y / cell))
        best, total_w, total_z = 0.0, 0.0, 0.0
        base, base_d = None, margin
        limit = margin + pad_blend
        for (x0, y0, x1, y1), shape in pad_grid.get(key, ()):
            if not (x0 - limit <= p.x <= x1 + limit and
                    y0 - limit <= p.y <= y1 + limit):
                continue
            d = polys_distance(p, shape["polys"])
            if d <= base_d:
                base, base_d = shape, d
            weight = smooth(1.0 - (d - margin) / pad_blend)
            if weight > 0:
                k = weight ** 2 / (d * d + 1.0) ** 2
                total_w += k
                total_z += k * shape["z"]
                best = max(best, weight)
        if base is not None:  # on a junction: exactly level
            return 1.0, base["z"]
        for a, b, za, zb, core in road_grid.get(key, ()):
            ab = b - a
            ll = ab.length_squared
            t = 0.0 if ll == 0 else max(0.0, min(1.0, (p - a).dot(ab) / ll))
            d = (p - a - ab * t).length
            weight = smooth(1.0 - (d - core) / max(blend, 0.01))
            if weight > 0:
                k = weight ** 2 / (d * d + 1.0) ** 2  # nearest road dominates
                total_w += k
                total_z += k * (za + (zb - za) * t)
                best = max(best, weight)
        return best, (total_z / total_w if total_w else 0.0)

    bm = bmesh.new()
    verts = [bm.verts.new(v) for v in terrain.verts]
    for t in terrain.tris:
        bm.faces.new([verts[i] for i in t])
    for _ in range(6):  # refine coarse ground so the flat bed can exist
        long_edges = [e for e in bm.edges
                      if e.calc_length() > cell_size * 1.5 and
                      influence((e.verts[0].co.xy + e.verts[1].co.xy) / 2)[0] > 0]
        if not long_edges:
            break
        bmesh.ops.subdivide_edges(bm, edges=long_edges, cuts=1,
                                  use_grid_fill=True)
        bmesh.ops.triangulate(bm, faces=bm.faces)
    for v in bm.verts:
        weight, height = influence(v.co.xy)
        if weight > 0:
            v.co.z += (height - v.co.z) * weight
    bm.verts.index_update()
    result = Terrain([v.co.copy() for v in bm.verts],
                     [tuple(v.index for v in f.verts) for f in bm.faces],
                     [(e.verts[0].index, e.verts[1].index) for e in bm.edges])
    bm.free()
    return result


def show_graded_terrain(source, terrain, out):
    materials = [m for m in source.data.materials if m] or [
        material("CG Ground", (0.09, 0.2, 0.06))]
    mesh_object("CityGen Terrain", terrain.verts, terrain.tris, materials[:1], out)
    # keep the original evaluated (empties stay on it), just out of sight
    source["citygen_display"] = source.display_type
    source["citygen_render"] = source.hide_render
    source.display_type = 'BOUNDS'
    source.hide_render = True


def restore_terrain():
    for obj in bpy.data.objects:
        if "citygen_display" in obj:
            obj.display_type = obj["citygen_display"]
            obj.hide_render = bool(obj["citygen_render"])
            del obj["citygen_display"]
            del obj["citygen_render"]


# ---------------------------------------------------------------- road geometry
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
        if level:  # deck stays flat across, only climbs and descends
            out.append((p.x, p.y, max(zc, zl, zr) + lift, 0.0))
        else:
            z = max(zc, (zl + zr) * 0.5)
            out.append((p.x, p.y, z + lift, math.atan2(zl - zr, width)))
    return out


def fill_holes(co, tris, covered, largest=80.0):
    """Cover small gaps enclosed by the junction surface."""
    sides = defaultdict(list)
    for i, t in enumerate(tris):
        for k in range(3):
            sides[tuple(sorted((t[k], t[(k + 1) % 3])))].append(i)
    seen = set()
    for start in range(len(tris)):
        if covered[start] or start in seen:
            continue
        seen.add(start)
        region, stack, area, enclosed = [], [start], 0.0, True
        while stack:
            i = stack.pop()
            region.append(i)
            a, b, c = (co[v] for v in tris[i])
            area += abs((b - a).cross(c - a)) * 0.5
            for k in range(3):
                key = tuple(sorted((tris[i][k], tris[i][(k + 1) % 3])))
                if len(sides[key]) < 2:
                    enclosed = False  # reaches the outside
                for j in sides[key]:
                    if not covered[j] and j not in seen:
                        seen.add(j)
                        stack.append(j)
        if enclosed and area <= largest:
            for i in region:
                covered[i] = True


def build_surface(terrain, polys, offset):
    """
    Triangulate the junction outlines together with the terrain edges, so the
    surface lies exactly on the ground and overlapping outlines stay one mesh.
    """
    verts, outline = [], []
    for q in polys:
        k = len(verts)
        verts.extend(q)
        outline += [(k + i, k + (i + 1) % len(q)) for i in range(len(q))]
    pts = [p for q in polys for p in q]
    x0, x1 = min(p.x for p in pts), max(p.x for p in pts)
    y0, y1 = min(p.y for p in pts), max(p.y for p in pts)
    remap, edges = {}, outline
    for a, b in terrain.edges:
        va, vb = terrain.verts[a], terrain.verts[b]
        if (max(va.x, vb.x) < x0 or min(va.x, vb.x) > x1 or
                max(va.y, vb.y) < y0 or min(va.y, vb.y) > y1):
            continue
        for i in (a, b):
            if i not in remap:
                remap[i] = len(verts)
                verts.append(terrain.verts[i].xy.copy())
        edges.append((remap[a], remap[b]))
    co, _e, tris, _ov, _oe, _of = delaunay_2d_cdt(verts, edges, [], 0, EPS)

    # keep triangles whose middle lies inside one of the polygons
    cell = 20.0
    grid = defaultdict(list)
    for q in polys:
        for i in range(math.floor(min(p.x for p in q) / cell),
                       math.floor(max(p.x for p in q) / cell) + 1):
            for j in range(math.floor(min(p.y for p in q) / cell),
                           math.floor(max(p.y for p in q) / cell) + 1):
                grid[(i, j)].append(q)
    covered = []
    for tri in tris:
        mid = (co[tri[0]] + co[tri[1]] + co[tri[2]]) / 3
        near = grid.get((math.floor(mid.x / cell), math.floor(mid.y / cell)), ())
        covered.append(bool(near) and polys_distance(mid, near) <= 0.01)
    fill_holes(co, tris, covered)
    used, out, kept = {}, [], []
    for tri, keep in zip(tris, covered):
        if not keep:
            continue
        a, b, c = (co[i] for i in tri)
        area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
        if abs(area) < 1e-5:
            continue
        for i in tri:
            if i not in used:
                used[i] = len(out)
                p = co[i]
                out.append(Vector((p.x, p.y,
                                   terrain.height_or_near(p.x, p.y) + offset)))
        face = [used[i] for i in tri]
        kept.append(face if area > 0 else face[::-1])
    return out, kept


def poly_spline(data, points):
    spline = data.splines.new('POLY')
    spline.points.add(len(points) - 1)
    for sp, pt in zip(spline.points, points):
        sp.co = (pt[0], pt[1], pt[2], 1)
        if len(pt) > 3:
            sp.tilt = pt[3]


def road_profile(name, width, top, depth):
    """Flat deck with side skirts, drawn in the XY plane (X across, Y up)."""
    half = width * 0.5
    return profile_object(name, [(-half, top - depth), (-half, top),
                                 (half, top), (half, top - depth)])


def profile_object(name, points):
    obj = bpy.data.objects.get(name)
    if obj is None:
        data = bpy.data.curves.new(name, 'CURVE')
        obj = bpy.data.objects.new(name, data)
    obj.data.splines.clear()
    poly_spline(obj.data, [(x, y, 0) for x, y in points])
    col = bpy.data.collections.get(PROFILES_NAME)
    if col is None:
        col = bpy.data.collections.new(PROFILES_NAME)
    scene = bpy.context.scene
    if col.name not in scene.collection.children:
        scene.collection.children.link(col)
    if obj.name not in col.objects:
        col.objects.link(obj)
    obj.hide_render = True
    obj.hide_viewport = True
    return obj


def profile_width(obj):
    xs = []
    for spline in obj.data.splines:
        xs += [p.co.x for p in spline.bezier_points or spline.points]
    if not xs or max(xs) - min(xs) <= 0:
        raise ValueError(f"Profile '{obj.name}' has no width along X")
    return (max(xs) - min(xs)) * abs(obj.scale.x)


def curve_object(name, splines, profile, mat, out):
    if not splines:
        return None
    data = bpy.data.curves.new(name, 'CURVE')
    data.dimensions = '3D'
    data.twist_mode = 'Z_UP'
    data.bevel_mode = 'OBJECT'
    data.bevel_object = profile
    data.materials.append(mat)
    for points in splines:
        poly_spline(data, points)
    obj = bpy.data.objects.new(name, data)
    obj[TAG] = True
    out.objects.link(obj)
    return obj


def get_road_curves(terrain_obj):
    return sorted((o for o in terrain_obj.children if o.type == 'CURVE'
                   and o.visible_get()), key=lambda o: o.name)


def curve_polylines(obj):
    """World space 2D polylines of a hand drawn road curve."""
    mw = obj.matrix_world
    lines = []
    for spline in obj.data.splines:
        if spline.type == 'BEZIER':
            knots = list(spline.bezier_points)
            if spline.use_cyclic_u:
                knots.append(knots[0])
            pts = []
            for a, b in zip(knots, knots[1:]):
                pts += interpolate_bezier(a.co, a.handle_right, b.handle_left,
                                          b.co, 24)[1 if pts else 0:]
        else:  # poly; NURBS follows its control points
            pts = [p.co.to_3d() for p in spline.points]
            if spline.use_cyclic_u and pts:
                pts.append(pts[0])
        flat = [(mw @ p).xy.copy() for p in pts]
        flat = [p for i, p in enumerate(flat)
                if i == 0 or (p - flat[i - 1]).length > 0.05]
        if len(flat) > 1:
            lines.append(flat)
    return lines


def dashes(pts, length, gap):
    total, t, out = length_of(pts), gap, []
    while t + length <= total - gap:
        out.append(cut(pts, t, total - t - length))
        t += length + gap
    return out


# ---------------------------------------------------------------- elevated roads
def bezier2d(p0, p1, p2, p3):
    """Cubic curve in the XY plane, about one point every 5 m."""
    n = max(8, int((p3 - p0).length / 5.0))
    return [p.xy for p in interpolate_bezier(p0.to_3d(), p1.to_3d(),
                                             p2.to_3d(), p3.to_3d(), n)]


def blend_highway(lines, foot, out_dir, reach, blend):
    """Lead a nearby highway into an elevated road end. True on success.

    Near the highway's end, that end is re-routed into the ramp (instead of
    into the city). Alongside the middle of a highway, a branch is added.
    """
    near = []
    for k, (pts, width, kind) in enumerate(lines):
        if kind != 1:
            continue
        u = 0.0
        for a, b in zip(pts, pts[1:]):
            d, seg = seg_dist(foot, a, b), b - a
            if d <= reach:
                t = (foot - a).dot(seg) / max(seg.length_squared, EPS)
                near.append((d, k, u + seg.length * max(0.0, min(1.0, t))))
            u += seg.length
    for _d, k, u in sorted(near):
        pts, width, kind = lines[k]
        total = length_of(pts)
        terminus = min(u, total - u) <= 150.0
        if u < total - u:  # measure towards the nearer end
            pts, u = pts[::-1], total - u
        # pick a point ahead of the ramp end, so the curve has no loop;
        # first away from the highway's end, else merge from the other side
        for shortest in (blend, blend * 0.4):
            for forward in (True, False):
                v = u
                while 0.0 < v < total:
                    c, heading, _ = point_at(pts, v)
                    gap = c - foot
                    if (gap.length >= shortest and
                            gap.normalized().dot(out_dir) > 0.5):
                        if not forward:
                            heading = -heading
                        h = gap.length * 0.4
                        curve = bezier2d(c, c + heading * h,
                                         foot + out_dir * h, foot)
                        if heading.dot(out_dir) > -0.3:
                            break  # would arrive against the ramp direction
                        if terminus and forward:
                            kept = cut(pts, 0.0, total - v)
                            lines[k] = (kept[:-1] + curve, width, kind)
                        else:
                            lines.append((curve, width, kind))
                        return True
                    v += -5.0 if forward else 5.0
    return False


def crosses_road(curve, lines, width):
    """True if a link cuts across or runs along a road before its far end."""
    goal = curve[-1]
    for pts, other, _kind in lines:
        clear = (width + other) * 0.5
        alongside = 0.0  # length spent overlapping this road
        for a, b in zip(curve, curve[1:]):
            p = (a + b) * 0.5
            if ((p - goal).length > clear + 8.0 and
                    any(seg_dist(p, c, d) < clear
                        for c, d in zip(pts, pts[1:]))):
                alongside += (b - a).length
        if alongside > 14.0:
            return True
        for c, d in zip(pts, pts[1:]):
            for a, b in zip(curve, curve[1:]):
                hit = intersect_line_line_2d(a, b, c, d)
                if hit is not None and (hit - goal).length > 1.0:
                    return True
    return False


def ground_link(lines, foot, out_dir, targets, width, reach, min_ahead):
    """Curve from a ramp foot to the best road ahead of it, or None.

    Prefers close and straight ahead; meets the side of a road at 45 degrees
    or more, so a proper junction can be built there, and never cuts across
    another road on the way.
    """
    found = []
    for pts, _width, _kind in lines[:targets]:
        for a, b in zip(pts, pts[1:]):
            length = (b - a).length
            if length < EPS:
                continue
            n = max(1, int(length / 5.0))
            for i in range(n + 1):
                q = a.lerp(b, i / n)
                if (len(pts) == 2 and 0 < i < n and
                        min(i, n - i) * length / n < 20.0):
                    continue  # too close to a street corner for two junctions
                gap = q - foot
                if not 25.0 <= gap.length <= reach:
                    continue
                d = gap / gap.length
                ahead = d.dot(out_dir)
                # only a road's real end may be met head on
                end = ((i == 0 and a is pts[0]) or
                       (i == n and b is pts[-1]))
                if ahead < min_ahead or (not end and
                                   abs(d.dot((b - a) / length)) > 0.7):
                    continue
                value = gap.length * (1.0 + 3.0 * (1.0 - ahead))
                found.append((value, len(found), q))
    for _value, _n, q in sorted(found):
        mid = foot + out_dir * ((q - foot).length * 0.5)
        curve = bezier2d(foot, foot.lerp(mid, 2 / 3), q.lerp(mid, 2 / 3), q)
        if not crosses_road(curve, lines, width):
            return curve
    return None


def connect_elevated(lines, pts, width, s, targets):
    """Join both ends of an elevated road to the ground network.

    Changes `lines` and returns (deck line, [how each end was joined]).
    """
    joined = []
    for _ in range(2):  # work on the last point, then flip
        how = None
        # first a short link straight ahead, then search wider and wider
        for reach, min_ahead in ((150.0, 0.5), (400.0, 0.2),
                                 (float('inf'), -0.5)):
            for back in (0.0, 35.0, 70.0):  # pull the ramp back to make room
                total = length_of(pts)
                if back > total * 0.4:
                    break
                trial = cut(pts, 0.0, back) if back else pts
                foot = trial[-1]
                before = point_at(trial, max(0.0, length_of(trial) - 10.0))[0]
                out_dir = (foot - before).normalized()
                if not back and reach == 150.0 and blend_highway(
                        lines, foot, out_dir, s.highway_reach,
                        max(60.0, width * 5)):
                    how = "highway"
                else:
                    link = ground_link(lines, foot, out_dir, targets, width,
                                       reach, min_ahead)
                    if link:
                        lines.append((link, width, 2))
                        how = "junction"
                if how:
                    pts = trial
                    break
            if how:
                break
        joined.append(how or "open")
        pts = pts[::-1]
    return pts, joined


def elevated_profile(terrain, pts, width, height, ramp, lift, closed):
    """Deck points (x, y, z) along a 2D line: ramp up, stay level, ramp down."""
    along = [0.0]
    for a, b in zip(pts, pts[1:]):
        along.append(along[-1] + (b - a).length)
    total = along[-1]
    if not closed and total < ramp * 2:  # too short: lower it, keep the grade
        height *= total / (ramp * 2)
        ramp = total * 0.5
    ground = []
    for i, p in enumerate(pts):
        d = (pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]).normalized()
        n = Vector((-d.y, d.x)) * width * 0.5
        # same height rule as ground roads, so ramp feet meet them flush
        zl, zc, zr = (terrain.height_or_near(q.x, q.y)
                      for q in (p + n, p, p - n))
        ground.append(max(zc, (zl + zr) * 0.5))

    def window(values, reduce, reach=40.0):
        return [reduce([v for v, t in zip(values, along) if abs(t - u) <= reach])
                for u in along]

    # smooth line over the hills that never dips below the ground
    top = window(window(ground, max), lambda v: sum(v) / len(v))
    out = []
    for p, g, t, u in zip(pts, ground, top, along):
        f = 1.0 if closed else max(0.0, min(1.0, u / ramp, (total - u) / ramp))
        f = f * f * (3 - 2 * f)
        out.append(Vector((p.x, p.y, g + (max(t, g) - g + height) * f + lift)))
    return out


def offset_line(pts, side):
    out = []
    for i, p in enumerate(pts):
        d = (pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]).xy.normalized()
        out.append((p.x - d.y * side, p.y + d.x * side, p.z))
    return out


def add_pillars(terrain, deck, width, depth, spacing, roads, verts, faces):
    """Columns with a cap beam; moved along the deck to miss ground roads."""
    size = max(1.2, width * 0.14)
    total, u = length_of(deck), spacing * 0.5
    while u < total:
        for shift in (0.0, 0.2, -0.2, 0.4, -0.4):
            v = max(0.0, min(total, u + shift * spacing))
            p, d, _ = point_at(deck, v)
            ground = terrain.height_or_near(p.x, p.y)
            under = p.z - depth
            if under - ground < 1.5 or roads.hit(p.xy, size):
                continue
            d = d.xy.normalized()
            n = Vector((-d.y, d.x))

            def rect(half_along, half_across):
                a, b = d * half_along, n * half_across
                c = p.xy
                return [c - a - b, c + a - b, c + a + b, c - a + b]

            cap = min(0.8, (under - ground) * 0.3)
            add_box(verts, faces, rect(size * 0.5, size * 0.5),
                    ground - 1.0, under - cap)
            add_box(verts, faces, rect(size * 0.6, width * 0.42),
                    under - cap, under + 0.05)
            break
        u += spacing


# ---------------------------------------------------------------- buildings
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


def add_box(verts, faces, rect, z0, z1):
    k = len(verts)
    verts += [Vector((p.x, p.y, z)) for z in (z0, z1) for p in rect]
    faces += [(k + 4, k + 5, k + 6, k + 7)]
    faces += [(k + i, k + (i + 1) % 4, k + (i + 1) % 4 + 4, k + i + 4)
              for i in range(4)]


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


# ---------------------------------------------------------------- generate
def material(name, color, rough=0.9):
    mat = bpy.data.materials.get(name)
    if mat is None:
        mat = bpy.data.materials.new(name)
        mat.diffuse_color = (*color, 1)
        mat.use_nodes = True
        bsdf = next(n for n in mat.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
        bsdf.inputs["Base Color"].default_value = (*color, 1)
        bsdf.inputs["Roughness"].default_value = rough
    return mat


def mesh_object(name, verts, faces, mats, out, indices=None):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    for m in mats:
        me.materials.append(m)
    if indices:
        me.polygons.foreach_set("material_index", indices)
    me.update()
    obj = bpy.data.objects.new(name, me)
    obj[TAG] = True
    out.objects.link(obj)
    return obj


def clear_output():
    restore_terrain()
    col = bpy.data.collections.get(OUTPUT_NAME)
    if col is None:
        return
    for obj in [o for o in col.objects if o.get(TAG)]:
        kind, data = obj.type, obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        if data is not None and data.users == 0:
            if kind == 'MESH':
                bpy.data.meshes.remove(data)
            elif kind == 'CURVE':
                bpy.data.curves.remove(data)


def output_collection(scene):
    col = bpy.data.collections.get(OUTPUT_NAME)
    if col is None:
        col = bpy.data.collections.new(OUTPUT_NAME)
    if col.name not in scene.collection.children:
        scene.collection.children.link(col)
    return col


def generate(context):
    scene = context.scene
    s = scene.citygen
    if s.terrain is None or s.terrain.type != 'MESH':
        raise ValueError("Pick a terrain mesh first")
    empties = get_city_empties(s.terrain)
    drawn = get_road_curves(s.terrain)
    if not empties and not drawn:
        raise ValueError("Parent city empties or road curves to the terrain")
    if s.buildings is None:
        raise ValueError("Pick a building collection")
    if s.buildings.name == OUTPUT_NAME:
        raise ValueError("The building collection cannot be the output")
    protos = prototypes(s.buildings)
    if not protos:
        raise ValueError("The building collection contains no meshes")

    clear_output()
    context.view_layer.update()
    terrain = Terrain.from_object(s.terrain, context.evaluated_depsgraph_get())
    out = output_collection(scene)
    rng = random.Random(s.seed)

    sites = [(e.matrix_world.translation.xy.copy(), e.citygen_radius)
             for e in empties]
    cities = []
    for members, links in merge_cities(sites, s.merge_gap):
        big = max(members, key=lambda i: sites[i][1])
        angle = empties[big].matrix_world.to_euler().z   # rotate empty = rotate grid
        city = City(sites, members, links, angle, s)
        city.build_grid(terrain, s)
        if city.edges:
            cities.append(city)
    if not cities and not drawn:
        raise ValueError("No streets fit. Check city radius, block size, "
                         "max slope and that empties are over the terrain")

    # widths come from the profile when the user supplies one
    street_w = (profile_width(s.street_profile) if s.street_profile
                else s.street_width)
    highway_w = (profile_width(s.highway_profile) if s.highway_profile
                 else s.highway_width)

    lines = []  # (points, width, kind): 0 street, 1 highway
    for city in cities:
        for a, b in city.edges:
            lines.append(([city.nodes[a], city.nodes[b]], street_w, 0))

    highway_count = 0
    for i, j in highway_links(cities, s.extra_highways):
        a, b = cities[i], cities[j]
        # join the two street intersections that face each other
        na = min(a.nodes.values(), key=lambda p: (p - b.center).length)
        nb = min(b.nodes.values(), key=lambda p: (p - na).length)
        lines.append((astar(terrain, cities, na, nb, s), highway_w, 1))
        highway_count += 1

    for obj in drawn:
        if obj.citygen_elevated:
            continue  # built separately, above the ground network
        width = obj.citygen_width or street_w
        kind = 1 if width >= highway_w else 2  # 2: drawn narrow road
        lines += [(pts, width, kind) for pts in curve_polylines(obj)]

    elevated, ends = [], []
    targets = len(lines)  # ramps may join these roads, not each other's links
    for obj in drawn:
        if not obj.citygen_elevated:
            continue
        width = obj.citygen_width or highway_w
        closed = any(sp.use_cyclic_u for sp in obj.data.splines)
        for pts in curve_polylines(obj):
            if not closed:
                pts, joined = connect_elevated(lines, pts, width, s, targets)
                ends += joined
            elevated.append((obj, pts, width, closed))
    _state["ends"] = ends

    nodes, edges = split_at_crossings(lines)
    # first pass finds the junctions, so each can get a level base
    chains, junctions = make_chains(nodes, edges)
    _roads, inner, mouths = solve_junctions(chains, junctions, s.corner_radius)
    shapes = junction_shapes(mouths, inner)
    for shape in shapes:
        pts = [p for poly in shape["polys"] for p in poly]
        zs = [terrain.height_or_near(p.x, p.y) for p in pts]
        shape["z"] = sum(zs) / len(zs)

    segments, steepest = [], 0.0
    if any(kind == 1 for _w, kind in edges.values()):
        nodes, edges, segments, _heights, steepest = highway_profile_heights(
            terrain, nodes, edges, shapes, s)
    chains, junctions = make_chains(nodes, edges)
    roads_cut, _inner, _mouths = solve_junctions(chains, junctions,
                                                 s.corner_radius)

    if segments or shapes:
        terrain = flatten_terrain(terrain, segments, shapes, s.shoulder_blend,
                                  max(street_w, highway_w))
        show_graded_terrain(s.terrain, terrain, out)

    lift, depth = s.road_offset, s.skirt_depth
    asphalt = material("CG Street", (0.045, 0.045, 0.05))
    dark = material("CG Highway", (0.02, 0.02, 0.025))
    paint = material("CG Marking", (0.8, 0.75, 0.55))
    concrete = material("CG Concrete", (0.25, 0.24, 0.22))
    auto_street = road_profile("CG Auto Street", street_w, 0.0, depth)
    auto_highway = road_profile("CG Auto Highway", highway_w, 0.0, depth)

    splines = defaultdict(list)  # (profile, material, label) -> splines
    marks = []
    for c in roads_cut:
        big = c["kind"] == 1
        width = c["width"]
        profile = (s.highway_profile or auto_highway) if big else (
            s.street_profile or auto_street)
        if abs(width - (highway_w if big else street_w)) > 0.01:
            profile = road_profile(f"CG Auto {width:.1f}", width, 0.0, depth)
        road = drape(terrain, respace(c["trimmed"], s.road_step),
                     width, lift, big)
        label = "CG Highways" if big else "CG Streets"
        splines[(profile, dark if big else asphalt, label)].append(road)
        if s.markings:
            # cut from the road itself, so dashes stay on it at any spacing
            for dash in dashes([Vector(p) for p in road],
                               6 if big else 3, 4 if big else 3):
                marks.append([(p.x, p.y, p.z + 0.08, p.w) for p in dash])
    for (profile, mat, label), group in splines.items():
        curve_object(label, group, profile, mat, out)

    if marks:
        flat = profile_object("CG Auto Marking", [(-0.15, 0), (0.15, 0)])
        curve_object("CG Markings", marks, flat, paint, out)

    kerbs = []
    polys = [poly for shape in shapes for poly in shape["polys"]]
    if polys:
        verts, faces = build_surface(terrain, polys, lift)
        mesh_object("CG Junction Surfaces", verts, faces, [asphalt], out)
        kerbs = kerb_lines(verts, faces, shapes)
    if kerbs:
        kerb = profile_object("CG Auto Kerb", [(-0.2, -depth), (-0.2, 0.15),
                                               (0.2, 0.15), (0.2, -depth)])
        kerbs = [respace(line, s.road_step) for line in kerbs]
        curve_object("CG Junction Curves", kerbs, kerb, concrete, out)

    roads = SegmentIndex(s.block_size)
    for pts, width, _kind in lines:
        for a, b in zip(pts, pts[1:]):
            roads.add(a, b, width * 0.5)

    deck_depth = 1.2
    pillar_v, pillar_f, decks = [], [], []
    for obj, pts, width, closed in elevated:
        deck = elevated_profile(
            terrain, respace(pts, s.road_step), width, obj.citygen_height,
            obj.citygen_ramp, lift + 0.03, closed)
        decks.append((obj, deck, width))
    # pillars avoid ground roads, so place them all before adding the decks
    for _obj, deck, width in decks:
        add_pillars(terrain, deck, width, deck_depth, s.pillar_spacing,
                    roads, pillar_v, pillar_f)
    if decks:
        flat = profile_object("CG Auto Marking", [(-0.15, 0), (0.15, 0)])
        barrier = profile_object("CG Auto Barrier",
                                 [(-0.2, -0.1), (-0.2, 1.0),
                                  (0.2, 1.0), (0.2, -0.1)])
    for obj, deck, width in decks:
        profile = road_profile(f"CG Auto Deck {width:.1f}", width, 0.0,
                               deck_depth)
        curve_object("CG Elevated Roads", [[(p.x, p.y, p.z) for p in deck]],
                     profile, dark, out)
        curve_object("CG Barriers",
                     [offset_line(deck, side * (width * 0.5 - 0.2))
                      for side in (1, -1)], barrier, concrete, out)
        if s.markings:
            curve_object("CG Elevated Markings",
                         [[(p.x, p.y, p.z + 0.08) for p in dash]
                          for dash in dashes(deck, 6, 4)], flat, paint, out)
        for a, b in zip(deck, deck[1:]):  # no buildings under or through
            roads.add(a.xy, b.xy, width * 0.5)
    if pillar_v:
        mesh_object("CityGen Pillars", pillar_v, pillar_f, [concrete], out)

    occ = Occupancy(s.block_size)
    found_v, found_f = [], []
    count = 0
    for city in cities:
        count += place_buildings(terrain, city, protos, roads, occ, out, s,
                                 rng, found_v, found_f)
    if found_v:
        mesh_object("CityGen Foundations", found_v, found_f, [concrete], out)
    return len(cities), highway_count, count, len(mouths), steepest


# ---------------------------------------------------------------- auto update



def signature(context):
    s = context.scene.citygen
    if s.terrain is None:
        return None
    ev = s.terrain.evaluated_get(context.evaluated_depsgraph_get())
    me = ev.to_mesh()
    heights = tuple(round(v.co.z, 3) for v in me.vertices)
    shape = (len(heights), hash(heights))
    ev.to_mesh_clear()

    def flat(m):
        return tuple(round(v, 3) for row in m for v in row)

    return (shape, flat(s.terrain.matrix_world),
            tuple((e.name, flat(e.matrix_world), round(e.citygen_radius, 2))
                  for e in get_city_empties(s.terrain)),
            tuple((o.name, o.citygen_width, o.citygen_elevated,
                   o.citygen_height, o.citygen_ramp, tuple(
                tuple(round(v, 2) for p in line for v in p)
                for line in curve_polylines(o)))
                  for o in get_road_curves(s.terrain)))


def run_auto_update():
    context = bpy.context
    s = getattr(context.scene, "citygen", None)
    if s is None or not s.auto_update or context.mode != 'OBJECT':
        return None
    _state["busy"] = True
    try:
        sig = signature(context)
        if sig is not None and sig != _state["signature"]:
            _state["signature"] = sig
            generate(context)
            context.view_layer.update()
    except ValueError as err:
        print("CityGen:", err)
    finally:
        _state["busy"] = False
    return None


@persistent
def on_depsgraph_update(scene, depsgraph):
    s = getattr(scene, "citygen", None)
    if _state["busy"] or s is None or not s.auto_update:
        return
    # debounce: regenerate once things have been still for a moment
    if bpy.app.timers.is_registered(run_auto_update):
        bpy.app.timers.unregister(run_auto_update)
    bpy.app.timers.register(run_auto_update, first_interval=0.6)


# ---------------------------------------------------------------- UI
class CityGenSettings(bpy.types.PropertyGroup):
    terrain: PointerProperty(name="Terrain", type=bpy.types.Object,
                             poll=lambda self, o: o.type == 'MESH' and not o.get(TAG))
    buildings: PointerProperty(name="Buildings", type=bpy.types.Collection)
    seed: IntProperty(name="Seed", default=1)
    block_size: FloatProperty(name="Block Size", default=45, min=10, unit='LENGTH')
    street_width: FloatProperty(name="Street Width", default=8, min=1, unit='LENGTH')
    highway_width: FloatProperty(name="Highway Width", default=14, min=2, unit='LENGTH')
    road_step: FloatProperty(
        name="Point Distance", default=2.5, min=0.5, unit='LENGTH',
        description="Distance between curve points (roads, highways, junction "
                    "curves). Smaller follows hills and bends more closely")
    road_offset: FloatProperty(name="Road Lift", default=0.25, min=0.001, unit='LENGTH')
    skirt_depth: FloatProperty(name="Skirt Depth", default=0.8, min=0, unit='LENGTH')
    corner_radius: FloatProperty(name="Corner Radius", default=4, min=0, unit='LENGTH')
    street_profile: PointerProperty(
        name="Street Profile", type=bpy.types.Object,
        poll=lambda self, o: o.type == 'CURVE',
        description="Cross section curve (X across, Y up). Empty = automatic")
    highway_profile: PointerProperty(
        name="Highway Profile", type=bpy.types.Object,
        poll=lambda self, o: o.type == 'CURVE',
        description="Cross section curve (X across, Y up). Empty = automatic")
    max_slope: FloatProperty(name="Max Street Slope", default=math.radians(20),
                             min=0.02, max=1.4, subtype='ANGLE')
    slope_avoidance: FloatProperty(name="Highway Slope Avoidance", default=1.0, min=0)
    highway_grade: FloatProperty(name="Max Grade %", default=8, min=1, max=40,
                                 description="Target climb limit; exceeded if two cities differ too much in height")
    highway_smoothing: FloatProperty(name="Hill Smoothing", default=60, min=0,
                                     max=300, unit='LENGTH')
    shoulder_blend: FloatProperty(name="Shoulder Blend", default=20, min=1,
                                  unit='LENGTH',
                                  description="Width of the slope back to the ground")
    extra_highways: IntProperty(name="Extra Highways", default=0, min=0)
    merge_gap: FloatProperty(name="Merge Distance", default=30, min=0, unit='LENGTH',
                             description="Cities whose edges are closer than this merge")
    markings: BoolProperty(name="Lane Markings", default=True)
    highway_reach: FloatProperty(
        name="Highway Blend Distance", default=100, min=0, unit='LENGTH',
        description="A highway this close to an elevated road end leads into it")
    pillar_spacing: FloatProperty(name="Pillar Spacing", default=30, min=5,
                                  unit='LENGTH')
    building_scale: FloatProperty(name="Scale", default=1.0, min=0.01)
    building_gap: FloatProperty(name="Gap", default=2.0, min=0, unit='LENGTH')
    setback: FloatProperty(name="Setback", default=1.5, min=0, unit='LENGTH')
    downtown: FloatProperty(name="Tall Centre", default=0.8, min=0, max=1,
                            subtype='FACTOR')
    max_foundation: FloatProperty(name="Max Foundation", default=4, min=0,
                                  unit='LENGTH')
    front_rotation: FloatProperty(name="Front Rotation", default=0, subtype='ANGLE',
                                  description="Turn if building fronts are not -Y")
    auto_update: BoolProperty(name="Auto Update", default=False)


class CITYGEN_OT_generate(bpy.types.Operator):
    bl_idname = "citygen.generate"
    bl_label = "Generate Cities"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        if context.mode != 'OBJECT':
            self.report({'ERROR'}, "Switch to Object Mode")
            return {'CANCELLED'}
        _state["busy"] = True
        try:
            n_city, n_road, n_build, n_junction, grade = generate(context)
            context.view_layer.update()
            _state["signature"] = signature(context)
        except ValueError as err:
            self.report({'ERROR'}, str(err))
            return {'CANCELLED'}
        finally:
            _state["busy"] = False
        self.report({'INFO'}, f"{n_city} cities, {n_road} highways, "
                              f"{n_junction} junctions, {n_build} buildings, "
                              f"steepest highway {grade * 100:.0f}%")
        ends = _state["ends"]
        if ends:
            self.report({'WARNING' if "open" in ends else 'INFO'},
                        f"Elevated road ends: {ends.count('highway')} to highway, "
                        f"{ends.count('junction')} to junction, "
                        f"{ends.count('open')} not connected")
        return {'FINISHED'}


class CITYGEN_OT_add_city(bpy.types.Operator):
    bl_idname = "citygen.add_city"
    bl_label = "Add City at 3D Cursor"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        terrain = context.scene.citygen.terrain
        if terrain is None:
            self.report({'ERROR'}, "Pick a terrain first")
            return {'CANCELLED'}
        empty = bpy.data.objects.new("City", None)
        empty.empty_display_type = 'PLAIN_AXES'
        empty.empty_display_size = 20
        context.collection.objects.link(empty)
        empty.parent = terrain
        context.view_layer.update()
        empty.matrix_world = Matrix.Translation(context.scene.cursor.location)
        for obj in context.selected_objects:
            obj.select_set(False)
        empty.select_set(True)
        context.view_layer.objects.active = empty
        return {'FINISHED'}


class CITYGEN_OT_add_elevated(bpy.types.Operator):
    bl_idname = "citygen.add_elevated"
    bl_label = "Add Elevated Road at 3D Cursor"
    bl_description = "Adds a road curve; edit its points to route it"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        terrain = context.scene.citygen.terrain
        if terrain is None:
            self.report({'ERROR'}, "Pick a terrain first")
            return {'CANCELLED'}
        if context.mode != 'OBJECT':
            self.report({'ERROR'}, "Switch to Object Mode")
            return {'CANCELLED'}
        data = bpy.data.curves.new("Elevated Road", 'CURVE')
        data.dimensions = '3D'
        spline = data.splines.new('BEZIER')
        spline.bezier_points.add(2)
        for point, x in zip(spline.bezier_points, (-150, 0, 150)):
            point.co = (x, 0, 0)
            point.handle_left_type = point.handle_right_type = 'AUTO'
        obj = bpy.data.objects.new("Elevated Road", data)
        context.collection.objects.link(obj)
        obj.parent = terrain
        context.view_layer.update()
        obj.matrix_world = Matrix.Translation(context.scene.cursor.location)
        obj.citygen_elevated = True
        for other in context.selected_objects:
            other.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
        return {'FINISHED'}


class CITYGEN_OT_clear(bpy.types.Operator):
    bl_idname = "citygen.clear"
    bl_label = "Clear"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        context.scene.citygen.auto_update = False
        clear_output()
        return {'FINISHED'}


class CITYGEN_OT_demo(bpy.types.Operator):
    bl_idname = "citygen.demo"
    bl_label = "Create Demo Scene"
    bl_description = "Adds a hilly terrain, box buildings and three city empties"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        scene = context.scene
        s = scene.citygen
        n, size = 160, 1000.0
        verts = [(size * (i / n - 0.5), size * (j / n - 0.5), 0)
                 for j in range(n + 1) for i in range(n + 1)]
        faces = [(k, k + 1, k + n + 2, k + n + 1)
                 for j in range(n) for k in range(j * (n + 1), j * (n + 1) + n)]
        me = bpy.data.meshes.new("Demo Terrain")
        me.from_pydata(verts, [], faces)
        me.materials.append(material("CG Ground", (0.09, 0.2, 0.06)))
        terrain = bpy.data.objects.new("Demo Terrain", me)
        scene.collection.objects.link(terrain)
        tex = bpy.data.textures.new("Demo Noise", 'CLOUDS')
        tex.noise_scale = 260
        mod = terrain.modifiers.new("Displace", 'DISPLACE')
        mod.texture, mod.strength, mod.mid_level = tex, 60, 0.5
        s.terrain = terrain

        col = bpy.data.collections.new("Demo Buildings")
        scene.collection.children.link(col)
        for i, (w, d, h) in enumerate(((10, 10, 7), (14, 10, 12),
                                       (12, 12, 24), (14, 14, 40))):
            v, f = [], []
            add_box(v, f, [Vector((-w / 2, -d / 2)), Vector((w / 2, -d / 2)),
                           Vector((w / 2, d / 2)), Vector((-w / 2, d / 2))], 0, h)
            me = bpy.data.meshes.new(f"House {i}")
            me.from_pydata(v, [], f)
            shade = 0.75 - i * 0.14
            me.materials.append(material(f"CG Demo {i}", (shade, shade * 0.8, 0.5)))
            obj = bpy.data.objects.new(f"House {i}", me)
            obj.location = (size * 0.6 + i * 25, 0, 0)
            col.objects.link(obj)
        s.buildings = col

        for x, y, r in ((-260, -200, 130), (-90, -150, 100), (240, 220, 140)):
            empty = bpy.data.objects.new("City", None)
            empty.empty_display_size = 20
            scene.collection.objects.link(empty)
            empty.parent = terrain
            empty.location = (x, y, 40)
            empty.citygen_radius = r
        context.view_layer.update()
        return {'FINISHED'}


class CITYGEN_PT_panel(bpy.types.Panel):
    bl_label = "Terrain City Generator"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "City"

    def draw(self, context):
        layout = self.layout
        s = context.scene.citygen
        layout.operator("citygen.demo", icon='EXPERIMENTAL')
        col = layout.column()
        col.prop(s, "terrain")
        col.prop(s, "buildings")
        col.operator("citygen.add_city", icon='EMPTY_AXIS')
        col.operator("citygen.add_elevated", icon='CURVE_BEZCURVE')
        obj = context.object
        if obj and obj.type == 'EMPTY' and s.terrain and obj.parent == s.terrain:
            col.prop(obj, "citygen_radius")
        if obj and obj.type == 'CURVE' and s.terrain and obj.parent == s.terrain:
            col.prop(obj, "citygen_width")
            col.prop(obj, "citygen_elevated")
            if obj.citygen_elevated:
                col.prop(obj, "citygen_height")
                col.prop(obj, "citygen_ramp")

        for title, props in (
                ("Cities", ("seed", "block_size", "street_width", "max_slope",
                            "merge_gap")),
                ("Highways", ("highway_width", "highway_grade",
                              "highway_smoothing", "shoulder_blend",
                              "slope_avoidance", "extra_highways", "highway_reach")),
                ("Buildings", ("building_scale", "building_gap", "setback",
                               "downtown", "max_foundation", "front_rotation")),
                ("Road Curves", ("street_profile", "highway_profile",
                                 "corner_radius", "road_step", "road_offset",
                                 "skirt_depth", "markings", "pillar_spacing"))):
            box = layout.box()
            box.label(text=title)
            for name in props:
                box.prop(s, name)

        layout.operator("citygen.generate", icon='MOD_BUILD')
        layout.prop(s, "auto_update")
        layout.operator("citygen.clear", icon='TRASH')


classes = (CityGenSettings, CITYGEN_OT_generate, CITYGEN_OT_add_city,
           CITYGEN_OT_add_elevated, CITYGEN_OT_clear, CITYGEN_OT_demo, CITYGEN_PT_panel)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Scene.citygen = PointerProperty(type=CityGenSettings)
    bpy.types.Object.citygen_radius = FloatProperty(
        name="City Radius", default=120, min=10, unit='LENGTH')
    bpy.types.Object.citygen_width = FloatProperty(
        name="Road Width", default=0, min=0, unit='LENGTH',
        description="0 = street width (elevated: highway width)")
    bpy.types.Object.citygen_elevated = BoolProperty(
        name="Elevated", default=False,
        description="Build this curve as a bridge road with ramps and pillars")
    bpy.types.Object.citygen_height = FloatProperty(
        name="Height", default=10, min=2, unit='LENGTH')
    bpy.types.Object.citygen_ramp = FloatProperty(
        name="Ramp Length", default=120, min=5, unit='LENGTH',
        description="Length of the climb at each end")
    bpy.app.handlers.depsgraph_update_post.append(on_depsgraph_update)


def unregister():
    if on_depsgraph_update in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(on_depsgraph_update)
    if bpy.app.timers.is_registered(run_auto_update):
        bpy.app.timers.unregister(run_auto_update)
    del bpy.types.Object.citygen_radius
    del bpy.types.Object.citygen_width
    del bpy.types.Object.citygen_elevated
    del bpy.types.Object.citygen_height
    del bpy.types.Object.citygen_ramp
    del bpy.types.Scene.citygen
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)


if __name__ == "__main__":
    register()
