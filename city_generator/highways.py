"""Highway routing between cities."""

import heapq
import math
from mathutils import Vector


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
