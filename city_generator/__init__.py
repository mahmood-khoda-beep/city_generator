bl_info = {
    "name": "Terrain City Generator",
    "author": "Claude",
    "version": (5, 1, 0),
    "blender": (3, 6, 0),
    "location": "3D View > Sidebar (N) > City",
    "description": "Cities from empties on a terrain, merged when close, linked by highways",
    "category": "Object",
}

import bpy
from bpy.app.handlers import persistent
from bpy.props import FloatProperty, IntProperty, PointerProperty

from .auto_update import on_depsgraph_update, run_auto_update
from .cities import get_city_empties, get_radius, make_sphere, set_radius
from .demo import CITYGEN_OT_demo
from .operators import CITYGEN_OT_add_city, CITYGEN_OT_clear, CITYGEN_OT_generate
from .properties import CityGenSettings
from .ui import CITYGEN_PT_city, CITYGEN_PT_panel

classes = (CityGenSettings, CITYGEN_OT_generate, CITYGEN_OT_add_city,
           CITYGEN_OT_clear, CITYGEN_OT_demo, CITYGEN_PT_panel,
           CITYGEN_PT_city)


@persistent
def convert_old_cities(*_args):
    """Show cities saved by older versions as spheres."""
    for scene in bpy.data.scenes:
        terrain = scene.citygen.terrain
        if terrain is not None:
            for empty in get_city_empties(terrain):
                make_sphere(empty)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Scene.citygen = PointerProperty(type=CityGenSettings)
    # stored radius of older versions, only read when converting their empties
    bpy.types.Object.citygen_radius = FloatProperty(default=120, min=10)
    bpy.types.Object.citygen_city_radius = FloatProperty(
        name="City Radius", min=10, unit='LENGTH',
        get=get_radius, set=set_radius)
    bpy.types.Object.citygen_connections = IntProperty(
        name="Connections", default=2, min=0,
        description="Most highways this city can have")
    bpy.types.Object.citygen_width = FloatProperty(
        name="Road Width", default=0, min=0, unit='LENGTH',
        description="0 = street width")
    bpy.app.handlers.depsgraph_update_post.append(on_depsgraph_update)
    bpy.app.handlers.load_post.append(convert_old_cities)


def unregister():
    if convert_old_cities in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(convert_old_cities)
    if on_depsgraph_update in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(on_depsgraph_update)
    if bpy.app.timers.is_registered(run_auto_update):
        bpy.app.timers.unregister(run_auto_update)
    del bpy.types.Object.citygen_radius
    del bpy.types.Object.citygen_city_radius
    del bpy.types.Object.citygen_connections
    del bpy.types.Object.citygen_width
    del bpy.types.Scene.citygen
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
