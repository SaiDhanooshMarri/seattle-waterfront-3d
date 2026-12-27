#!/bin/sh
# Rebuilds every data file from the cached raw data, in the right order (about 4 minutes).
cd "$(dirname "$0")/.." && P=${PYTHON:-python} && $P tools/build_scene.py > data/build.log && $P tools/build_horizon.py && $P tools/build_traffic.py && $P tools/finish_scene.py && $P tools/demo_paths.py && echo finished
