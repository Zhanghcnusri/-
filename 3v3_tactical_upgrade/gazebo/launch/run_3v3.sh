#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
SIZE="${1:-3}"
RED="${2:-JES}"
BLUE="${3:-MARL}"
if [ "$SIZE" != 1 ] && [ "$SIZE" != 3 ]; then echo 'Usage: bash run_3v3.sh [1|3] [JES|MARL] [JES|MARL]'; exit 2; fi
python3 -c 'from gz.transport13 import Node; from PIL import Image'
command -v gz >/dev/null
command -v ffmpeg >/dev/null
python3 "$ROOT/build_scene_3v3.py" --size "$SIZE"
python3 -u "$ROOT/run_3v3.py" --size "$SIZE" --name "gazebo_${SIZE}v${SIZE}_${RED}_vs_${BLUE}" --duration 90 --red-method "$RED" --blue-method "$BLUE"
