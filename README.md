# Seattle waterfront, an open 3D city scene

A 600 x 600 m piece of a real city that runs in the browser and doubles as a training ground for robots: streets, hills, piers, 1,500 houses, traffic, people, trees and water, built from open data and open textures.

**[Open the city in your browser](https://saidhanooshmarri.github.io/seattle-waterfront-3d/)** (about 30 MB, best on a computer with a graphics card)

![Skyline over the water](screenshots/skyline.jpg)

| | |
|---|---|
| ![Uphill street](screenshots/uphill.jpg) | ![Pavement with trees](screenshots/sidewalk.jpg) |
| ![Night after rain](screenshots/light_night.jpg) | ![Winter](screenshots/season_winter.jpg) |

## Why
Robot simulators often look like toy towns, or need a very large install. I wanted one place that looks right to a camera, has true sizes and true hills, and is small enough to run next to a training job on a laptop.

## Open it
Everything is static. Any web server on this folder will do, nothing has to be built:

```
python -m http.server 8000
```
Then open http://localhost:8000 in a browser with WebGL 2. On Windows you can also double-click `Open Seattle.bat`.
The page picks a quality level for your graphics card; add `?q=low`, `medium` or `high` to choose one.

| Key | |
|---|---|
| 1 to 4 | tracking shots |
| 5, 6, 7 | camera on the ambulance, on the pavement robot, free camera |
| W A S D, Q E, drag | move, down and up, look (Shift: faster, G: walk or fly) |
| N, M | next light (morning, midday, golden, dusk, night), next weather (fair, clear, cloudy, after rain) |
| B, V | season (summer, autumn, winter), wind (calm, breeze, strong) |
| T, C, R | time, clouds, wet streets (Shift: back) |
| L, H | quality, hide the panel |

The same settings work in the address, for example `?light=night&weather=rain&season=winter&wind=strong`.

## For robots
`data/seattle_v1.solid.npz` holds every solid thing at the place where the viewer draws it, and `robot/city.py` turns it into a MuJoCo model with one call. This geometry is frozen as version 1, so a policy trained today still fits later pictures.
Recorded drives and flights can be played back in the scene. See [robot/README.md](robot/README.md).

## What is real and what is made up
**Real, from open data:** the street plan, the hills, footprints of the houses, roof heights (measured from a public lidar survey), most trees with their height and crown, the shoreline and the piers, the hills at the horizon.

**Made up:** every facade, shop, sign and street name, window layouts, cars, people, traffic, signal timing, street furniture where the map has none. Shop signs are plain trade words. Well-known buildings have a neutral front, and public artworks are left out on purpose.

## How it is built
1. `tools/fetch*.py` download map, elevation, lidar points and textures once.
2. `tools/build_scene.py` makes one local frame in metres, cuts streets, kerbs, ramps and pavements into the hills and measures the roofs.
3. The viewer grows the rest when the page loads: facades with rooms behind the windows, cars, people, trees.
4. `tools/export_solid.mjs` and `tools/build_solid.py` write the solid file from what the viewer draws, and `tools/freeze.py check` proves that the two still agree.

Rendering (three.js with own shaders): physically based materials, sky and sun computed for any hour, four shadow maps with soft edges, light and reflections from 16 street-level probes, planar reflections in water and puddles, relief on the ground, light shining through leaves, wind that moves trees, wires and loose leaves together, ambient occlusion, sun shafts, bloom.

## Cost
Measured in Chrome at 1920 x 1080 on a laptop with an NVIDIA GeForce RTX 3070 graphics card, level "high":

| | |
|---|---|
| time for one picture | 12 to 14 ms (about 70 pictures per second) |
| main memory of the whole browser | 1,180 MB working set, 1,590 MB reserved |
| graphics memory | 790 MB |
| download | about 30 MB |

## Limits
- It is an approximation. Heights of 33 houses are estimates, small things may be missing or misplaced.
- Cars only drive straight on, now and then two moving cars overlap at a junction, and people do not cross the streets yet.
- Outside the 600 x 600 m square the houses are simple and nothing moves.
- The solid model has simple shapes: a tree is a trunk and an ellipsoid.
- Tested on one Windows laptop with Chrome only, not on phones or other browsers.

## What you may do with it
| Part | Licence | In plain words |
|---|---|---|
| code | [MIT](LICENSE) | use it for anything, keep the licence text, no warranty |
| `data/` | [ODbL 1.0](data/LICENSE.md) | use it for anything, credit "© OpenStreetMap contributors", share changed versions of the data under the same licence |
| textures and models in `assets/` | CC0 1.0 | use them for anything |
| three.js in `vendor/` | MIT | keep its licence text |

Pictures and films of the scene need the line "© OpenStreetMap contributors" with them. All sources with links, authors and changes are in [SOURCES.md](SOURCES.md).

## Disclaimer
This project is for learning, research and demonstration. The scene is an approximation and must not be used for navigation, surveying, safety or emergency purposes. It is provided as is, without any warranty.
It is not affiliated with or endorsed by the City of Seattle, OpenStreetMap, the U.S. Geological Survey or any company. Street names and shop signs are invented; any likeness to a real business is a coincidence.
If you believe something should be removed, please open an issue.

## Credits
Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), ODbL 1.0. Map services and data available from U.S. Geological Survey, National Geospatial Program. Lidar: USGS, NV5 Geospatial. Textures and models: [Poly Haven](https://polyhaven.com). Rendering library: [three.js](https://threejs.org).
