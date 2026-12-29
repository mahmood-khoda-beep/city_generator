"""Junction shapes, surfaces and kerbs."""

from collections import defaultdict
import math
from mathutils import Vector
from mathutils.geometry import delaunay_2d_cdt

from .constants import EPS
from .geometry import (SegmentIndex,
    cut,
    length_of,
    point_at,
    polys_distance,
    strip_quads)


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
    Returns (verts, faces, outline faces). The outline faces also hold the
    zero-area triangles: without them kerb_lines sees cracks as holes.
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
    used, out, kept, whole = {}, [], [], []
    for tri, keep in zip(tris, covered):
        if not keep:
            continue
        a, b, c = (co[i] for i in tri)
        area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
        for i in tri:
            if i not in used:
                used[i] = len(out)
                p = co[i]
                out.append(Vector((p.x, p.y,
                                   terrain.height_or_near(p.x, p.y) + offset)))
        face = [used[i] for i in tri]
        whole.append(face)
        if abs(area) >= 1e-5:  # leave slivers out of the mesh
            kept.append(face if area > 0 else face[::-1])
    return out, kept, whole
