"""Demo scene."""

import bpy
from mathutils import Vector

from .geometry import add_box
from .scene_utils import material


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
            scene.collection.objects.link(empty)
            empty.parent = terrain
            empty.location = (x, y, 40)
            context.view_layer.update()
            empty.citygen_city_radius = r
        context.view_layer.update()
        return {'FINISHED'}
