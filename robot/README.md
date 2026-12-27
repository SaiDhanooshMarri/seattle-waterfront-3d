# The city for robots: geometry v1

`data/seattle_v1.solid.npz` (1.5 MB) holds everything that is solid in the scene, at the places and sizes that the viewer draws.
`robot/city.py` reads it with numpy only and can add the city to a MuJoCo model.

**Frozen.** Positions and sizes in v1 do not change any more, so a policy trained today still fits tomorrow. Looks (light, leaves, seasons, people, moving cars) may change.
The larger area (below) contains v1 unchanged. `python tools/freeze.py check` proves both: checksums of the file, and a comparison with what the viewer draws.

## Frame
Metres, z up. x runs uphill across the avenues, y along the shore, towards the north-west. z = 0 is the NAVD88 zero, close to sea level; the water is at z = 1.3.
Origin: 47.6055 N, 122.3392 W; the frame is turned by 31.7 degrees. The detailed square is x, y = -300 to 300. `City.latlon(x, y)` gives a rough position on the globe.
Quaternions are (w, x, y, z). Yaw is counted from +x, against the clock.

## Use
```python
from city import City                       # run from robot/, or add it to sys.path
c = City()                                  # City(park=True) adds the park layer: wheel, playground, new trees, benches
c.surface(x, y)                             # height of street, pavement or ramp; numbers or arrays
c.kerb_dist(x, y)                           # metres to the kerb, above 0 = pavement (limit 6)
c.labels[int(c.label(x, y))]                # water street sidewalk crossing planting building parking deck steep stairs ramp
c.walkable(x, y); c.random_points(rng, 10, ('sidewalk',))
lane, s, left = c.nearest_lane(x, y)        # c.lanes[lane] is its centre line in driving direction
c.stops(lane); c.signal(phase, t); c.turns(lane)

spec = c.mujoco(area=(-60, -140, 60, 0))    # mujoco.MjSpec; add a robot, then spec.compile()
c.kind_of(model, geom_id)                   # 'building', 'car', 'tree_crown', 'city_ground' ...
```
`mujoco()` options: `area` (build only a part, much faster), `grid` (0.25 m gives a sharp kerb for wheels and legs, 0.5 m is enough for drones),
`crowns` (True solid, False only visible, None left out), `far` (houses outside the square), `small` (wires, bicycles, posts and so on).
Geom group 1 is what a camera or lidar sees, group 2 the water surface (no contact), group 3 only touches: the thin panels that stand for the cables of the railings.

## The larger area: 900 x 1800 m
Five parts lie around the first square: `data/seattle_large_{n,s,ne,e,se}.solid.npz`, same format, each in its own local frame (`meta.offset` is its middle, `meta.half` its half size). All six together cover x = -300 to 600, y = -900 to 900.
```python
from large import LargeCity
L = LargeCity()                             # or LargeCity(('n', 's')) for some parts
L.surface(x, y); L.kerb_dist(x, y); L.shore_dist(x, y); L.label(x, y)      # one frame, that of v1
simple, convex = L.solids()                 # every solid of all parts, each house once
c, offset = L.parts[1]; c.mujoco(area=...)  # one part as a MuJoCo model, in its local frame
```
Inside the first square every answer is that of v1. Lanes, signals and moving traffic exist in the first square only. Unlike v1, the outer parts are not frozen yet.
Bridges over streets lie on an embankment there. `python robot/check_large.py` compares v1 point by point, measures the steps where parts meet (highest: 7 cm, at one steep cut) and drops boxes in every part.

## In the file
| arrays | content |
|---|---|
| `meta` | JSON text: licence, origin, names of kinds and labels, signal timing |
| `ground` (601 x 601, cm) | ground without kerbs, one point per metre, row = y; each square is cut from (0,0) to (1,1) |
| `kerb_dist`, `shore_dist` (2400 x 2400) | (value - 128) * 6 / 127 metres; cell 0.25 m; positive = pavement, land |
| `label` (1200 x 1200) | kind of place, cell 0.5 m |
| `ramps` | dropped kerbs: x, y, direction into the pavement, half width, length, flare |
| `prim_*` | boxes, cylinders, capsules, ellipsoids: type, kind, object, position, quaternion, MuJoCo half sizes |
| `cvx_*` | convex pieces (houses, cars): points `cvx_vert[cvx_start[i]:cvx_start[i+1]]` |
| `obj_*` | one entry per object: kind, position, yaw |
| `lane_*`, `stop_*`, `turn_*` | centre lines, stop lines along the lane, connections between lanes |
| `stop_lines`, `crossings`, `signal_pos` | painted lines (two end points), crossings (two ends and width), signal poles (x, y, z, yaw, phase) |
| `far_ground` (241 x 241, cm) | coarse ground every 10 m, x, y = -1200 to 1200 |

Signals: 44 s cycle, 18 s green, 3 s yellow; phase 0 starts green at t = 0, phase 1 at t = 22 s.

## Simplified on purpose
- Under the piers the ground is solid down to the sea bed; the piles stand in it.
- Shrubs, grass, people, birds, the ferry and moving cars are not solid. Boats stand still.
- A tree is a straight trunk and an ellipsoid crown. Branches and leaves of the picture lie inside the crown.
- Cars are two convex hulls (body and cabin). Tables with chairs, crates and similar things are boxes.
- Very small parts of houses (window sills, vents, pickets) are missing; balconies, awnings, cornices, fire escapes and roof units are there.

## Checks
`python robot/check.py drop camera speed`. Results on a laptop with MuJoCo 3.17:
- **Drop**: 20 boxes on streets, pavements, ramps, decks, stairs, roofs and cars: all came to rest on the surface, lowest corner within 1 mm.
- **Camera**: 144,000 rays from ten places against the distances in the picture: 98.6 % agree within 25 cm or 1 %, median difference 0 to 1.4 cm per picture. The rest: the space under the piers, branches, rounded car bodies, thin edges.
- **Free lanes**: along all 39 lanes and 69 turns a space 2.4 m wide and 3.3 m high is free of solid things.

| part | ready in | geoms | model | step with 4 wheeled robots |
|---|---|---|---|---|
| 120 x 140 m, 0.25 m ground | 0.3 s | 1,540 | 3 MB | 0.2 ms |
| whole city, 0.5 m ground, without small things | 2.7 s | 15,195 | 25 MB | 0.6 ms |
| whole city, 0.25 m ground | 7.3 s | 23,401 | 48 MB | 0.8 ms |

## Licence
The solid file is derived from OpenStreetMap, © OpenStreetMap contributors, and is available under the Open Database License 1.0. Heights: U.S. Geological Survey, public domain. The code is MIT.
An approximation for learning and research. Not for navigation, surveying or safety use.

## Replay files
The viewer plays recorded paths of robots and vehicles: `city.addPaths(url_or_object, { loop, t0 })`. Metres, seconds, same frame.
```json
{ "dt": 0.1, "objects": [ { "id": "robot1", "model": "robot", "color": "#ffffff", "pos": [[0, 0, 5]], "quat": [[1, 0, 0, 0]] } ] }
```
`model`: sedan, hatch, suv, van, pickup, bus, ambulance, robot, drone. Use `yaw` (one number per step) in place of `quat` for things on wheels. `t` (one time per step) replaces `dt` when the steps are uneven.
`"lay": 1` sets the wheels on the street, `brake` (0 or 1 per step) switches the brake lights, and `null` or `0` in `pos` means "not there". `tools/demo_paths.py` writes a small example.
