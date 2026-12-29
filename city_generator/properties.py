"""Add-on settings."""

import bpy
import math
from bpy.props import BoolProperty, FloatProperty, IntProperty, PointerProperty

from .constants import TAG


class CityGenSettings(bpy.types.PropertyGroup):
    terrain: PointerProperty(name="Terrain", type=bpy.types.Object,
                             poll=lambda self, o: o.type == 'MESH' and not o.get(TAG))
    buildings: PointerProperty(name="Buildings", type=bpy.types.Collection)
    seed: IntProperty(name="Seed", default=1)
    block_size: FloatProperty(name="Block Size", default=45, min=10, unit='LENGTH')
    street_width: FloatProperty(name="Street Width", default=8, min=1, unit='LENGTH')
    highway_width: FloatProperty(name="Highway Width", default=14, min=2, unit='LENGTH')
    road_step: FloatProperty(
        name="Point Distance", default=2.5, min=0.5, unit='LENGTH',
        description="Distance between curve points (roads, highways, junction "
                    "curves). Smaller follows hills and bends more closely")
    road_offset: FloatProperty(name="Road Lift", default=0.25, min=0.001, unit='LENGTH')
    skirt_depth: FloatProperty(name="Skirt Depth", default=0.8, min=0, unit='LENGTH')
    corner_radius: FloatProperty(name="Corner Radius", default=4, min=0, unit='LENGTH')
    street_profile: PointerProperty(
        name="Street Profile", type=bpy.types.Object,
        poll=lambda self, o: o.type == 'CURVE',
        description="Cross section curve (X across, Y up). Empty = automatic")
    highway_profile: PointerProperty(
        name="Highway Profile", type=bpy.types.Object,
        poll=lambda self, o: o.type == 'CURVE',
        description="Cross section curve (X across, Y up). Empty = automatic")
    max_slope: FloatProperty(name="Max Street Slope", default=math.radians(20),
                             min=0.02, max=1.4, subtype='ANGLE')
    slope_avoidance: FloatProperty(name="Highway Slope Avoidance", default=1.0, min=0)
    highway_grade: FloatProperty(name="Max Grade %", default=8, min=1, max=40,
                                 description="Target climb limit; exceeded if two cities differ too much in height")
    highway_smoothing: FloatProperty(name="Hill Smoothing", default=60, min=0,
                                     max=300, unit='LENGTH')
    shoulder_blend: FloatProperty(name="Shoulder Blend", default=20, min=1,
                                  unit='LENGTH',
                                  description="Width of the slope back to the ground")
    extra_highways: IntProperty(name="Extra Highways", default=0, min=0)
    merge_gap: FloatProperty(name="Merge Distance", default=30, min=0, unit='LENGTH',
                             description="Cities whose edges are closer than this merge")
    markings: BoolProperty(name="Lane Markings", default=True)
    building_scale: FloatProperty(name="Scale", default=1.0, min=0.01)
    building_gap: FloatProperty(name="Gap", default=2.0, min=0, unit='LENGTH')
    setback: FloatProperty(name="Setback", default=1.5, min=0, unit='LENGTH')
    downtown: FloatProperty(name="Tall Centre", default=0.8, min=0, max=1,
                            subtype='FACTOR')
    max_foundation: FloatProperty(name="Max Foundation", default=4, min=0,
                                  unit='LENGTH')
    front_rotation: FloatProperty(name="Front Rotation", default=0, subtype='ANGLE',
                                  description="Turn if building fronts are not -Y")
    auto_update: BoolProperty(name="Auto Update", default=False)
