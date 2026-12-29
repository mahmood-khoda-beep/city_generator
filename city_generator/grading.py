"""Highway heights and terrain cut and fill."""

import bmesh
from collections import defaultdict
import math

from .geometry import polys_distance
from .scene_utils import material, mesh_object
from .terrain import Terrain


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
