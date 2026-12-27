# Sources and licences

Every file of this repository falls under one row of the last table. Licence pages were read on 2026-12-26 (Pine Bark: 2026-12-27).
Everything not listed as somebody else's work was written or drawn for this project.

## Data
| Source | Where | Licence as stated there | What was changed |
|---|---|---|---|
| OpenStreetMap | https://www.openstreetmap.org/copyright, fetched through https://overpass-api.de | Open Database License 1.0, credit "© OpenStreetMap contributors" | Turned into a local frame in metres; streets, kerbs, crossings, signals, buildings and trees cleaned, simplified and completed; all names of businesses, buildings and streets removed or replaced by invented ones |
| USGS 3D Elevation Program, elevation service | https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer | U.S. public domain, credit "Map services and data available from U.S. Geological Survey, National Geospatial Program" | Resampled to the local frame, smoothed under streets, used for the ground and the hills at the horizon |
| USGS lidar survey WA_KingCo_1_2021 | https://registry.opendata.aws/usgs-lidar/ | U.S. public domain; survey record at NOAA lists CC0, credit "USGS, NV5 Geospatial" | Roof heights, tree places and tree sizes measured from the points; the points themselves are not included |

The park along the shore (`data/park_v1.json`, `data/park_v1.solid.npz`, `data/park_bikes.json`, made by `tools/build_park.py`) uses the outlines of beds, lawn, playground area and bike path and the place of the fountain from the same OpenStreetMap extract. No new source was added. The wheel, playground, fountain, kiosks, benches, extra trees and planting are own designs, not models of real objects.

## Textures and models (Poly Haven, all CC0 1.0, https://polyhaven.com/license)
Made smaller (1024 x 1024), channels repacked; models converted to a plain binary file. CC0 asks for no credit; the authors are named with thanks.

| File | Asset | Author |
|---|---|---|
| `assets/ground_0_*.jpg` | https://polyhaven.com/a/asphalt_02 | Rob Tuytel |
| `assets/ground_1_*.jpg` | https://polyhaven.com/a/concrete_floor_worn_001 | Dimitrios Savva, Rico Cilliers |
| `assets/ground_2_*.jpg` | https://polyhaven.com/a/rectangular_paving | Dimitrios Savva |
| `assets/ground_3_*.jpg` | https://polyhaven.com/a/square_cobblestone | Sơn Nguyễn |
| `assets/ground_4_*.jpg` | https://polyhaven.com/a/wood_planks_grey | Rob Tuytel |
| `assets/ground_5_*.jpg` | https://polyhaven.com/a/brown_mud_leaves_01 | Rob Tuytel |
| `assets/wall_3_*.jpg` | https://polyhaven.com/a/granite_tile_03 | Charlotte Baglioni |
| `assets/wall_4_*.jpg` | https://polyhaven.com/a/concrete_wall_006 | Dario Barresi, Charlotte Baglioni |
| `assets/wall_5_*.jpg` | https://polyhaven.com/a/white_stucco | Amal Kumar |
| `assets/wall_6_*.jpg` | https://polyhaven.com/a/box_profile_metal_sheet | Amal Kumar |
| `assets/wall_7_*.jpg` | https://polyhaven.com/a/weathered_plank_siding | Dimitrios Savva |
| `assets/wall_8_*.jpg` | https://polyhaven.com/a/rock_wall_08 | Amal Kumar |
| `assets/wall_9_*.jpg` | https://polyhaven.com/a/gravel_concrete_03 | Charlotte Baglioni |
| `assets/bark_*.jpg` | https://polyhaven.com/a/pine_bark | Dimitrios Savva |
| `assets/covered_car*` | https://polyhaven.com/a/covered_car | MP |
| `assets/outdoor_table_chair_set_01*` | https://polyhaven.com/a/outdoor_table_chair_set_01 | James Ray Cock |
| `assets/exterior_aircon_unit*` | https://polyhaven.com/a/exterior_aircon_unit | Monsta3D |
| `assets/planter_box_02*` | https://polyhaven.com/a/planter_box_02 | James Ray Cock |

## Libraries
| Library | Use | Licence |
|---|---|---|
| three.js r170, https://github.com/mrdoob/three.js | included in `vendor/three`, unchanged | MIT, text in `vendor/three/LICENSE` |
| NumPy, SciPy, Pillow | only to rebuild the data, not included | BSD-3-Clause, BSD-3-Clause, MIT-CMU |
| MuJoCo, https://github.com/google-deepmind/mujoco | optional, for `robot/`, not included | Apache-2.0 |

## Ideas used (no code taken)
Single scattering atmosphere, parallel-split and percentage-closer soft shadows, interior mapping, relief mapping, space colonisation for trees (Runions, Lane, Prusinkiewicz), the pipe model for branches,
the GGX reflection model, intelligent driver model (Treiber et al.), the published LAZ point format (Martin Isenburg). Each file names the ideas it uses in its first lines.

## Files in this repository
| Files | Made by | Licence |
|---|---|---|
| `index.html`, `js/*.js`, `js/fx/*.js`, `test/*.mjs`, `tools/*.py`, `tools/*.mjs`, `tools/build_all.sh`, `tools/build_tiles.sh`, `test/*.py`, `robot/*.py`, `Open Seattle.bat`, `.gitignore`, `.nojekyll`, `release_files.txt` | this project | MIT |
| `README.md`, `SOURCES.md`, `THIRD_PARTY_NOTICES.md`, `tools/film.sh`, `LICENSE`, `robot/README.md` | this project | MIT |
| `data/*.json`, `data/tiles/*.json`, `data/seattle_v1.solid.npz`, `data/seattle_large_*.solid.npz`, `data/park_v1.solid.npz`, `data/LICENSE.md` | this project, from OpenStreetMap and USGS | ODbL 1.0 |
| `assets/wall_0_*.jpg`, `assets/wall_1_*.jpg`, `assets/wall_2_*.jpg` (bricks, drawn by `tools/make_bricks.py`), `assets/materials.json`, `assets/shaders.bin` (this project's shader texts, packed), `assets/start.jpg` (picture of the scene, keep the line "© OpenStreetMap contributors") | this project | MIT |
| all other files in `assets/` | see the table above | CC0 1.0 |
| `vendor/three/LICENSE`, `vendor/three/build/*.js`, `vendor/three/addons/utils/*.js` | three.js authors | MIT |
| `screenshots/*.jpg` | this project | free to use; keep the line "© OpenStreetMap contributors" |
