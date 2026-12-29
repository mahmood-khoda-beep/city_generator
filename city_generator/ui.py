"""Sidebar panel."""

import bpy


class CITYGEN_PT_panel(bpy.types.Panel):
    bl_label = "Terrain City Generator"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "City"

    def draw(self, context):
        layout = self.layout
        s = context.scene.citygen
        layout.operator("citygen.demo", icon='EXPERIMENTAL')
        col = layout.column()
        col.prop(s, "terrain")
        col.prop(s, "buildings")
        col.operator("citygen.add_city", icon='EMPTY_AXIS')
        obj = context.object
        if obj and obj.type == 'EMPTY' and s.terrain and obj.parent == s.terrain:
            col.prop(obj, "citygen_radius")
        if obj and obj.type == 'CURVE' and s.terrain and obj.parent == s.terrain:
            col.prop(obj, "citygen_width")

        for title, props in (
                ("Cities", ("seed", "block_size", "street_width", "max_slope",
                            "merge_gap")),
                ("Highways", ("highway_width", "highway_grade",
                              "highway_smoothing", "shoulder_blend",
                              "slope_avoidance", "extra_highways")),
                ("Buildings", ("building_scale", "building_gap", "setback",
                               "downtown", "max_foundation", "front_rotation")),
                ("Road Curves", ("street_profile", "highway_profile",
                                 "corner_radius", "road_step", "road_offset",
                                 "skirt_depth", "markings"))):
            box = layout.box()
            box.label(text=title)
            for name in props:
                box.prop(s, name)

        layout.operator("citygen.generate", icon='MOD_BUILD')
        layout.prop(s, "auto_update")
        layout.operator("citygen.clear", icon='TRASH')
