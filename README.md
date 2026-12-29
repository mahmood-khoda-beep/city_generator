# Terrain City Generator

Blender add-on: cities from empties on a terrain, merged when close, linked by highways.

## Install
1. Download `releases/city_generator-5.0.2.zip` (do not unzip it).
2. In Blender: Edit > Preferences > Add-ons > Install from Disk (Install... on older versions).
3. Enable "Terrain City Generator". The panel is in the 3D View sidebar (N) > City.

Remove the old single-file version of the add-on first.

## Files (in `city_generator/`)
| File | Feature |
|---|---|
| `__init__.py` | Add-on info, register / unregister |
| `cities.py` | City merging and street grids |
| `highways.py` | Highway routing |
| `grading.py` | Highway heights, terrain cut and fill |
| `road_curves.py` | Hand drawn road curves |
| `road_network.py` | Road graph |
| `junctions.py` | Junction surfaces and kerbs |
| `road_mesh.py` | Draping roads on the ground |
| `markings.py` | Lane markings |
| `buildings.py` | Building placement |
| `generator.py` | Runs all features |
| `auto_update.py` | Auto update |
| `properties.py`, `operators.py`, `ui.py` | Settings, buttons, panel |
| `demo.py` | Demo scene |
| `terrain.py`, `geometry.py`, `scene_utils.py`, `constants.py` | Shared helpers |
