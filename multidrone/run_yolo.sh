#!/bin/bash
# Prefer the dedicated CUDA runtime without changing the flight/RL Python environment.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
YOLO_VENV="${CATSWARM_YOLO_VENV:-${XDG_DATA_HOME:-$HOME/.local/share}/catswarm/yolo-cuda}"
if [ -n "${CATSWARM_YOLO_PYTHON:-}" ]; then
    YOLO_PYTHON="$CATSWARM_YOLO_PYTHON"
elif [ -x "$YOLO_VENV/bin/python" ]; then
    YOLO_PYTHON="$YOLO_VENV/bin/python"
elif [ -n "${PYTHON:-}" ] && [ "$PYTHON" != python3 ]; then
    YOLO_PYTHON="$PYTHON"
elif [ -x "$HERE/../../venv/bin/python" ]; then
    YOLO_PYTHON="$HERE/../../venv/bin/python"
else
    YOLO_PYTHON=python3
fi
exec "$YOLO_PYTHON" "$HERE/yolo_det_bridge.py" "$@"
