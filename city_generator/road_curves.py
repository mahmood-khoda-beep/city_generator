"""Hand drawn road curves."""

from mathutils.geometry import interpolate_bezier


def get_road_curves(terrain_obj):
    return sorted((o for o in terrain_obj.children if o.type == 'CURVE'
                   and o.visible_get()), key=lambda o: o.name)


def curve_polylines(obj):
    """World space 2D polylines of a hand drawn road curve."""
    mw = obj.matrix_world
    lines = []
    for spline in obj.data.splines:
        if spline.type == 'BEZIER':
            knots = list(spline.bezier_points)
            if spline.use_cyclic_u:
                knots.append(knots[0])
            pts = []
            for a, b in zip(knots, knots[1:]):
                pts += interpolate_bezier(a.co, a.handle_right, b.handle_left,
                                          b.co, 24)[1 if pts else 0:]
        else:  # poly; NURBS follows its control points
            pts = [p.co.to_3d() for p in spline.points]
            if spline.use_cyclic_u and pts:
                pts.append(pts[0])
        flat = [(mw @ p).xy.copy() for p in pts]
        flat = [p for i, p in enumerate(flat)
                if i == 0 or (p - flat[i - 1]).length > 0.05]
        if len(flat) > 1:
            lines.append(flat)
    return lines
