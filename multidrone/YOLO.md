# Host YOLO runtime

Both simulator launchers use `multidrone/run_yolo.sh`. Model weights, JPEG source
(`5700`) and `DetectionFrame_v1` output (`7753`) are unchanged.

## CUDA setup (once)

```bash
bash multidrone/setup_yolo_gpu.sh
```

This installs a dedicated environment at
`${XDG_DATA_HOME:-$HOME/.local/share}/catswarm/yolo-cuda`, using the tested
PyTorch 2.11.0 / torchvision 0.26.0 CUDA 12.8 pair. The shared flight/RL Python
environment and NVIDIA driver are not changed. Installation needs several GB of
disk space; temporary wheel files go inside the dedicated environment by default.

On the next normal simulator start, YOLO automatically prefers this Python and
selects `cuda:0` when available. It logs its Python, PyTorch and selected device
in `/tmp/yolo_det_bridge.log`.

Detection is capped at **10 Hz** to reserve GPU time for Gazebo. The independent
preview is capped at **30 FPS**. The detector processes only the latest image;
old boxes are not republished as new detections while no image arrives.

## Overrides

| Environment | Meaning |
|---|---|
| `CATSWARM_YOLO_DEVICE=auto\|cpu\|cuda:0` | Default `auto`; explicit unavailable CUDA fails clearly |
| `CATSWARM_YOLO_HZ=10` | Maximum detection frequency; must be positive, finite and schedulable |
| `CATSWARM_YOLO_PYTHON=/path/to/python` | Explicit interpreter override, higher priority than the dedicated environment |
| `CATSWARM_YOLO_VENV=/path/to/venv` | Alternate dedicated environment for setup and launch |
| `CATSWARM_YOLO_WEIGHTS=/path/model.pt` | Existing weights override |

Without a dedicated environment, the launcher retains the existing `PYTHON` /
project-venv / system-Python fallback. Auto selection logs a warning if CUDA is
unavailable; it does not pretend CPU inference is GPU inference.

Direct launch with the same settings as the simulator:

```bash
bash multidrone/run_yolo.sh --device=cuda:0 --detect-hz=10
```

`--device` and `--detect-hz` override their environment defaults. `--jpeg-url`,
`--weights` and the existing `--ros` source option remain available. ROS mode also
requires ROS Python packages in the selected interpreter; the CUDA setup does not
install ROS.

For rollback, set `CATSWARM_YOLO_PYTHON` to the original project Python and
`CATSWARM_YOLO_DEVICE=cpu`, then restart only YOLO while not scanning/tracking.
No environment uninstall is needed.
