# YOLO CUDA runtime

Approved direction: use the CUDA environment demonstrated in the preceding experiment,
cap detection at 10 Hz to leave Gazebo headroom, preserve DetectionFrame_v1 and camera
preview behavior. Do not change the RL environment, model weights, flight code, sensor
rates or the adapter deployment. User request: “implement the gpu please”.

Use a dedicated runtime at `${XDG_DATA_HOME:-~/.local/share}/catswarm/yolo-cuda` rather
than replacing shared CPU PyTorch. Provide a repeatable setup script and a common
host launcher for both simulator backends. Explicit interpreter/device overrides
remain possible; auto device selection falls back to CPU on non-CUDA hosts and logs
the selected device. An explicitly requested unavailable GPU fails clearly.

Detection keeps only the newest frame and publishes at most 10 new detections/s.
Preview remains separately limited to 30 FPS, without republishing old boxes with
fresh detection timestamps. The existing asynchronous detector is retained.

Alternatives rejected: replacing shared PyTorch risks RL dependencies; unrestricted
GPU inference can contend with Gazebo. Initial scope excludes TensorRT, FP16,
batching, new model weights and flight-controller changes.

Live activation replaces only the YOLO process, not the simulator or adapters, and
only after checking the mission is not actively scanning/tracking. Commits/pushes
still require the repository's normal approval.
