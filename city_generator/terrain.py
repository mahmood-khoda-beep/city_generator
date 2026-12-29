"""Terrain height lookups."""

from mathutils.bvhtree import BVHTree
from mathutils import Vector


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
