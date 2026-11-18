#!/bin/bash
# Host-only runtime: do not replace the shared flight/RL environment's CPU PyTorch.
set -eu
YOLO_VENV="${CATSWARM_YOLO_VENV:-${XDG_DATA_HOME:-$HOME/.local/share}/catswarm/yolo-cuda}"
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
for shared in "$PROJECT/venv" "$PROJECT/.venv"; do
    if [ "$(realpath -m "$YOLO_VENV")" = "$(realpath -m "$shared")" ]; then
        echo "Refusing to replace the shared flight/RL environment; choose a dedicated CATSWARM_YOLO_VENV." >&2
        exit 1
    fi
done
python3 -m venv "$YOLO_VENV"
export TMPDIR="${TMPDIR:-$YOLO_VENV/.tmp}"
mkdir -p "$TMPDIR"
"$YOLO_VENV/bin/python" -m pip install --index-url https://download.pytorch.org/whl/cu128 \
    'torch==2.11.0+cu128' 'torchvision==0.26.0+cu128'
"$YOLO_VENV/bin/python" -m pip install \
    'ultralytics==8.4.207' 'opencv-python==4.11.0.86' 'numpy==1.26.4' pyzmq 'lap>=0.5.12'
"$YOLO_VENV/bin/python" -c 'import cv2, torch, ultralytics; assert torch.cuda.is_available(), "CUDA is unavailable: check the NVIDIA driver"; print("YOLO CUDA ready:", torch.cuda.get_device_name(0), torch.__version__)'
