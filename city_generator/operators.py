"""Generate, Add City and Clear buttons."""

import bpy
from mathutils import Matrix

from .auto_update import signature
from .constants import _state
from .generator import generate
from .scene_utils import clear_output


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


class CITYGEN_OT_clear(bpy.types.Operator):
    bl_idname = "citygen.clear"
    bl_label = "Clear"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        context.scene.citygen.auto_update = False
        clear_output()
        return {'FINISHED'}
