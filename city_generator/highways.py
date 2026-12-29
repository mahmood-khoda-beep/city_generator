"""Highway routing between cities."""

import heapq
import math
from mathutils import Vector

from .geometry import closest, length_of, resample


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


def highway_links(cities, limits):
    """
    City pairs to join by highway, nearest first, with no city exceeding its
    number of connections. Every city is reached first, spare connections
    are used afterwards.
    """
    pairs = sorted(((a.center - b.center).length, i, j)
                   for i, a in enumerate(cities)
                   for j, b in enumerate(cities) if i < j)
    parent = list(range(len(cities)))
    free = list(limits)
    spare = list(limits)  # free connections of each group, stored at its root
    groups = len(cities)

    def find(i):
        while parent[i] != i:
            i = parent[i]
        return i

    links = []

    def link(i, j):
        links.append((i, j))
        free[i] -= 1
        free[j] -= 1

    for _, i, j in pairs:
        a, b = find(i), find(j)
        if a == b or not free[i] or not free[j]:
            continue
        # do not close a group off while other cities still need to reach it
        if groups > 2 and spare[a] + spare[b] - 2 == 0:
            continue
        link(i, j)
        parent[a] = b
        spare[b] += spare[a] - 2
        groups -= 1
    for _, i, j in pairs:
        if (i, j) not in links and free[i] and free[j]:
            link(i, j)
    return links


def follow_existing(path, built, reach):
    """
    The parts of a new highway that need building. Where it would run alongside
    an earlier one it uses that road instead: two highways close together but
    not identical overlap and give long, broken junctions.
    """
    fine = resample(path, reach * 0.25)
    pieces, run = [], [fine[0]]  # run: the piece being built
    on = None  # (line index, point) of the road being used instead
    for k in range(1, len(fine) - 1):
        p = fine[k]
        ahead = (fine[k + 1] - fine[k - 1]).normalized()
        best = None
        for li, line in enumerate(built):
            following = on is not None and on[0] == li
            for a, b in zip(line, line[1:]):
                q = closest(p, a, b)
                d = (p - q).length
                if d > (reach * 1.3 if following else reach):
                    continue
                # joining needs a similar direction, so crossings stay crossings
                if not following and abs(ahead.dot((b - a).normalized())) < 0.8:
                    continue
                if best is None or d < best[0]:
                    best = (d, li, q)
        if best is None:
            if on is not None:  # leave the earlier road
                run, on = [on[1]], None
            run.append(p)
            continue
        _, li, q = best
        if on is None:  # join it, at an angle rather than a hook
            while len(run) > 1 and (run[-1] - q).length < reach * 1.2:
                run.pop()
            pieces.append(run + [q])
        elif on[0] != li:  # move over to another road
            pieces.append([on[1], q])
        on = (li, q)
    if on is not None:
        run = [on[1]]
    pieces.append(run + [fine[-1]])
    return [r for r in pieces if len(r) > 1 and length_of(r) > 1.0]
