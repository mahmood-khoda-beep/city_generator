"""Regenerates when the terrain, empties or curves change."""

import bpy
from bpy.app.handlers import persistent

from .cities import get_city_empties
from .constants import _state
from .generator import generate
from .road_curves import curve_polylines, get_road_curves


def signature(context):
    s = context.scene.citygen
    if s.terrain is None:
        return None
    ev = s.terrain.evaluated_get(context.evaluated_depsgraph_get())
    me = ev.to_mesh()
    heights = tuple(round(v.co.z, 3) for v in me.vertices)
    shape = (len(heights), hash(heights))
    ev.to_mesh_clear()

    def flat(m):
        return tuple(round(v, 3) for row in m for v in row)

    return (shape, flat(s.terrain.matrix_world),
            tuple((e.name, flat(e.matrix_world), round(e.citygen_city_radius, 2),
                   e.citygen_connections)
                  for e in get_city_empties(s.terrain)),
            tuple((o.name, o.citygen_width, tuple(
                tuple(round(v, 2) for p in line for v in p)
                for line in curve_polylines(o)))
                  for o in get_road_curves(s.terrain)))


def run_auto_update():
    context = bpy.context
    s = getattr(context.scene, "citygen", None)
    if s is None or not s.auto_update or context.mode != 'OBJECT':
        return None
    _state["busy"] = True
    try:
        sig = signature(context)
        if sig is not None and sig != _state["signature"]:
            _state["signature"] = sig
            generate(context)
            context.view_layer.update()
    except ValueError as err:
        print("CityGen:", err)
    finally:
        _state["busy"] = False
    return None


@persistent
def on_depsgraph_update(scene, depsgraph):
    s = getattr(scene, "citygen", None)
    if _state["busy"] or s is None or not s.auto_update:
        return
    # debounce: regenerate once things have been still for a moment
    if bpy.app.timers.is_registered(run_auto_update):
        bpy.app.timers.unregister(run_auto_update)
    bpy.app.timers.register(run_auto_update, first_interval=0.6)
