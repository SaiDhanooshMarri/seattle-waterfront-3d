#!/bin/sh
# Builds the tiles of the larger area from the cached raw data (about 3 minutes each):  sh tools/build_tiles.sh [n s ne e se]
cd "$(dirname "$0")/.." && P=${PYTHON:-python} && for k in ${@:-n s ne e se}; do $P tools/build_scene.py data/tiles/$k.area.json && $P tools/finish_scene.py data/tile_$k.scene.json && $P tools/pack_tiles.py $k && echo "tile $k finished" || { echo "tile $k FAILED"; exit 1; }; done
