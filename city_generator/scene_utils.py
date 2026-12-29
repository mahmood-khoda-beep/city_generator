"""Creating and clearing Blender objects, materials and profiles."""

import bpy

from .constants import OUTPUT_NAME, PROFILES_NAME, TAG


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


def restore_terrain():
    for obj in bpy.data.objects:
        if "citygen_display" in obj:
            obj.display_type = obj["citygen_display"]
            obj.hide_render = bool(obj["citygen_render"])
            del obj["citygen_display"]
            del obj["citygen_render"]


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


def poly_spline(data, points):
    spline = data.splines.new('POLY')
    spline.points.add(len(points) - 1)
    for sp, pt in zip(spline.points, points):
        sp.co = (pt[0], pt[1], pt[2], 1)
        if len(pt) > 3:
            sp.tilt = pt[3]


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


def road_profile(name, width, top, depth):
    """Flat deck with side skirts, drawn in the XY plane (X across, Y up)."""
    half = width * 0.5
    return profile_object(name, [(-half, top - depth), (-half, top),
                                 (half, top), (half, top - depth)])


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
