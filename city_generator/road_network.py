"""Turns road lines into a connected graph."""

from collections import defaultdict
import math
from mathutils.geometry import intersect_line_line_2d

from .geometry import seg_dist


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
