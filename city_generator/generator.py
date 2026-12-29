"""Runs all features to build the city."""

from collections import defaultdict
import random
from mathutils import Vector

from .buildings import Occupancy, place_buildings, prototypes
from .cities import (City,
    get_city_empties,
    make_sphere,
    merge_cities)
from .constants import OUTPUT_NAME
from .geometry import SegmentIndex, respace
from .grading import (flatten_terrain,
    highway_profile_heights,
    show_graded_terrain)
from .highways import astar, follow_existing, highway_links
from .junctions import (build_surface,
    junction_shapes,
    kerb_lines,
    solve_junctions)
from .markings import dashes
from .road_curves import curve_polylines, get_road_curves
from .road_mesh import drape
from .road_network import make_chains, split_at_crossings
from .scene_utils import (clear_output,
    curve_object,
    material,
    mesh_object,
    output_collection,
    profile_object,
    profile_width,
    road_profile)
from .terrain import Terrain


def generate(context):
    scene = context.scene
    s = scene.citygen
    if s.terrain is None or s.terrain.type != 'MESH':
        raise ValueError("Pick a terrain mesh first")
    empties = get_city_empties(s.terrain)
    drawn = get_road_curves(s.terrain)
    if not empties and not drawn:
        raise ValueError("Parent city empties or road curves to the terrain")
    if s.buildings is None:
        raise ValueError("Pick a building collection")
    if s.buildings.name == OUTPUT_NAME:
        raise ValueError("The building collection cannot be the output")
    protos = prototypes(s.buildings)
    if not protos:
        raise ValueError("The building collection contains no meshes")

    clear_output()
    context.view_layer.update()
    terrain = Terrain.from_object(s.terrain, context.evaluated_depsgraph_get())
    out = output_collection(scene)
    rng = random.Random(s.seed)

    for e in empties:
        make_sphere(e)
    sites = [(e.matrix_world.translation.xy.copy(), e.citygen_city_radius)
             for e in empties]
    cities, limits = [], []
    for members, links in merge_cities(sites, s.merge_gap):
        big = max(members, key=lambda i: sites[i][1])
        angle = empties[big].matrix_world.to_euler().z   # rotate empty = rotate grid
        city = City(sites, members, links, angle, s)
        city.build_grid(terrain, s)
        if city.edges:
            cities.append(city)
            # merged cities act as one: the largest setting counts
            limits.append(max(empties[i].citygen_connections for i in members))
    if not cities and not drawn:
        raise ValueError("No streets fit. Check city radius, block size, "
                         "max slope and that empties are over the terrain")

    # widths come from the profile when the user supplies one
    street_w = (profile_width(s.street_profile) if s.street_profile
                else s.street_width)
    highway_w = (profile_width(s.highway_profile) if s.highway_profile
                 else s.highway_width)

    lines = []  # (points, width, kind): 0 street, 1 highway
    for city in cities:
        for a, b in city.edges:
            lines.append(([city.nodes[a], city.nodes[b]], street_w, 0))

    highway_count, built = 0, []
    for i, j in highway_links(cities, limits):
        a, b = cities[i], cities[j]
        # join the two street intersections that face each other
        na = min(a.nodes.values(), key=lambda p: (p - b.center).length)
        nb = min(b.nodes.values(), key=lambda p: (p - na).length)
        for piece in follow_existing(astar(terrain, cities, na, nb, s), built,
                                     highway_w * 1.5):
            built.append(piece)
            lines.append((piece, highway_w, 1))
        highway_count += 1

    for obj in drawn:
        width = obj.citygen_width or street_w
        kind = 1 if width >= highway_w else 2  # 2: drawn narrow road
        lines += [(pts, width, kind) for pts in curve_polylines(obj)]

    nodes, edges = split_at_crossings(lines)
    # first pass finds the junctions, so each can get a level base
    chains, junctions = make_chains(nodes, edges)
    _roads, inner, mouths = solve_junctions(chains, junctions, s.corner_radius)
    shapes = junction_shapes(mouths, inner)
    for shape in shapes:
        pts = [p for poly in shape["polys"] for p in poly]
        zs = [terrain.height_or_near(p.x, p.y) for p in pts]
        shape["z"] = sum(zs) / len(zs)

    segments, steepest = [], 0.0
    if any(kind == 1 for _w, kind in edges.values()):
        nodes, edges, segments, _heights, steepest = highway_profile_heights(
            terrain, nodes, edges, shapes, s)
    chains, junctions = make_chains(nodes, edges)
    roads_cut, _inner, _mouths = solve_junctions(chains, junctions,
                                                 s.corner_radius)

    if segments or shapes:
        terrain = flatten_terrain(terrain, segments, shapes, s.shoulder_blend,
                                  max(street_w, highway_w))
        show_graded_terrain(s.terrain, terrain, out)

    lift, depth = s.road_offset, s.skirt_depth
    asphalt = material("CG Street", (0.045, 0.045, 0.05))
    dark = material("CG Highway", (0.02, 0.02, 0.025))
    paint = material("CG Marking", (0.8, 0.75, 0.55))
    concrete = material("CG Concrete", (0.25, 0.24, 0.22))
    auto_street = road_profile("CG Auto Street", street_w, 0.0, depth)
    auto_highway = road_profile("CG Auto Highway", highway_w, 0.0, depth)

    splines = defaultdict(list)  # (profile, material, label) -> splines
    marks = []
    for c in roads_cut:
        big = c["kind"] == 1
        width = c["width"]
        profile = (s.highway_profile or auto_highway) if big else (
            s.street_profile or auto_street)
        if abs(width - (highway_w if big else street_w)) > 0.01:
            profile = road_profile(f"CG Auto {width:.1f}", width, 0.0, depth)
        road = drape(terrain, respace(c["trimmed"], s.road_step),
                     width, lift, big)
        label = "CG Highways" if big else "CG Streets"
        splines[(profile, dark if big else asphalt, label)].append(road)
        if s.markings:
            # cut from the road itself, so dashes stay on it at any spacing
            for dash in dashes([Vector(p) for p in road],
                               6 if big else 3, 4 if big else 3):
                marks.append([(p.x, p.y, p.z + 0.08, p.w) for p in dash])
    for (profile, mat, label), group in splines.items():
        curve_object(label, group, profile, mat, out)

    if marks:
        flat = profile_object("CG Auto Marking", [(-0.15, 0), (0.15, 0)])
        curve_object("CG Markings", marks, flat, paint, out)

    kerbs = []
    polys = [poly for shape in shapes for poly in shape["polys"]]
    if polys:
        verts, faces, whole = build_surface(terrain, polys, lift)
        mesh_object("CG Junction Surfaces", verts, faces, [asphalt], out)
        kerbs = kerb_lines(verts, whole, shapes)
    if kerbs:
        kerb = profile_object("CG Auto Kerb", [(-0.2, -depth), (-0.2, 0.15),
                                               (0.2, 0.15), (0.2, -depth)])
        kerbs = [respace(line, s.road_step) for line in kerbs]
        curve_object("CG Junction Curves", kerbs, kerb, concrete, out)

    roads = SegmentIndex(s.block_size)
    for pts, width, _kind in lines:
        for a, b in zip(pts, pts[1:]):
            roads.add(a, b, width * 0.5)

    occ = Occupancy(s.block_size)
    found_v, found_f = [], []
    count = 0
    for city in cities:
        count += place_buildings(terrain, city, protos, roads, occ, out, s,
                                 rng, found_v, found_f)
    if found_v:
        mesh_object("CityGen Foundations", found_v, found_f, [concrete], out)
    return len(cities), highway_count, count, len(mouths), steepest
