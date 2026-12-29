# Terrain City Generator

A Blender add-on that builds cities on your terrain. Place empties where you want cities, choose your building models and click **Generate Cities**.

![Demo scene: two cities linked by a highway](images/demo.png)
*The demo scene, rendered in Blender.*

Created by Claude (Anthropic's AI), with direction and testing by [@mahmood-khoda-beep](https://github.com/mahmood-khoda-beep).

## Features
- **One city per sphere empty**, with its own radius and number of highway connections. Rotate the empty to rotate its street grid.
- **City merging** when cities are close or overlap.
- **Highways** that link the cities and avoid steep ground and city blocks.
- **Terrain cut and fill** under highways and junctions. Your original terrain mesh is not edited.
- **Junctions** with rounded corners and kerbs, plus lane markings.
- **Your own buildings**, placed along the streets facing the road.
- **Hand-drawn roads** from Blender curves.
- **Auto Update** when the terrain, empties or curves change.

## Requirements
Blender 3.6 or newer.

## Install
1. Download [`city_generator-5.1.0.zip`](releases/city_generator-5.1.0.zip). Do not unzip it.
2. In Blender: **Edit > Preferences > Add-ons > Install from Disk** (**Install...** on older versions).
3. Enable **Terrain City Generator**.

The panel is in the 3D View sidebar (**N**) > **City**. If you are upgrading, remove the old version first.

## Quick start
To try it straight away, open a new scene, click **Create Demo Scene**, then **Generate Cities**.

To use your own scene:
1. Make a terrain mesh. A subdivided plane with a Displace modifier works well.
2. Put your building models in a collection. Each building's front should face its local **-Y** axis.
3. In the panel, pick the **Terrain** and the **Buildings** collection.
4. Move the 3D cursor onto the terrain and click **Add City at 3D Cursor**. Repeat for each city.
5. Select a city sphere and set its **City Radius** and **Connections** in the **City Properties** panel. Scaling the sphere also changes the radius.
6. Click **Generate Cities**.

## Highway connections
**Connections** is the most highways a city can have. Nearby cities are linked first, so a city may get fewer if the others have none to spare. Set 0 for no highway. Merged cities count as one and use the largest value among them. Highways running side by side share one road.

## Hand-drawn roads
Parent a curve object to the terrain to turn it into a road. Select it to set **Road Width** (0 uses the street width). A road at least as wide as **Highway Width** is treated as a highway.

## Main settings
| Group | What you can change |
|---|---|
| Cities | Seed, block size, street width, maximum street slope, merge distance |
| Highways | Width, maximum grade, hill smoothing, shoulder blend, slope avoidance |
| Buildings | Scale, gap, setback, tall centre, maximum foundation, front rotation |
| Road Curves | Street and highway profiles, corner radius, point distance, road lift, skirt depth, markings |

## Editing the terrain after generating
The graded ground you see is a copy called **CityGen Terrain**. Your original terrain is shown as a bounding box.

To change displacement or other modifiers, select the **original terrain** in the Outliner, then generate again. **Clear** removes the generated city, restores the original view and turns Auto Update off.

## Troubleshooting
| Problem | Try |
|---|---|
| "No streets fit" | Increase City Radius or Max Street Slope, reduce Block Size, or lower the terrain strength |
| Few buildings | Increase Max Foundation, or use smaller buildings |
| Buildings face the wrong way | Adjust **Front Rotation** |

## Project layout (in `city_generator/`)
| File | Feature |
|---|---|
| `__init__.py` | Add-on info, register / unregister |
| `cities.py` | City merging and street grids |
| `highways.py` | Highway routing |
| `grading.py` | Highway heights, terrain cut and fill |
| `road_curves.py` | Hand-drawn road curves |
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
