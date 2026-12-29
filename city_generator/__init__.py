bl_info = {
    "name": "Terrain City Generator",
    "author": "Claude",
    "version": (5, 0, 1),
    "blender": (3, 6, 0),
    "location": "3D View > Sidebar (N) > City",
    "description": "Cities from empties on a terrain, merged when close, linked by highways",
    "category": "Object",
}

import bpy
from bpy.props import FloatProperty, PointerProperty

from .auto_update import on_depsgraph_update, run_auto_update
from .demo import CITYGEN_OT_demo
from .operators import CITYGEN_OT_add_city, CITYGEN_OT_clear, CITYGEN_OT_generate
from .properties import CityGenSettings
from .ui import CITYGEN_PT_panel

classes = (CityGenSettings, CITYGEN_OT_generate, CITYGEN_OT_add_city,
           CITYGEN_OT_clear, CITYGEN_OT_demo, CITYGEN_PT_panel)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Scene.citygen = PointerProperty(type=CityGenSettings)
    bpy.types.Object.citygen_radius = FloatProperty(
        name="City Radius", default=120, min=10, unit='LENGTH')
    bpy.types.Object.citygen_width = FloatProperty(
        name="Road Width", default=0, min=0, unit='LENGTH',
        description="0 = street width")
    bpy.app.handlers.depsgraph_update_post.append(on_depsgraph_update)


def unregister():
    if on_depsgraph_update in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(on_depsgraph_update)
    if bpy.app.timers.is_registered(run_auto_update):
        bpy.app.timers.unregister(run_auto_update)
    del bpy.types.Object.citygen_radius
    del bpy.types.Object.citygen_width
    del bpy.types.Scene.citygen
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
