# Aqaba validation record

Date: 2026-11-18

## Normal-checkout GUI integration

Installed in `/home/davidw2/Downloads/CatsSwarm` with **Harmonic → Aqaba reference
district** in the GUI. The existing collision-feedback additions are retained;
Aqaba ground, road and sidewalk collisions are named as terrain so ordinary
landings do not trigger the optional effect. Visual geometry and textures are
unchanged from the measured build below. The isolated workspaces are preserved.

Integration verification: 113 runtime tests passed (one opt-in Gazebo contact
test skipped), 21 map/asset checks passed, GUI tests and TypeScript checks passed.
The running GUI API lists Aqaba for Harmonic; its actual selector was exercised
and **Start Sim** is enabled. The four-drone launcher dry-run and prepared-world
SDF validation passed. The GUI's Start Sim button was left for the operator.

## Runtime results

NVIDIA RTX A1000 6 GB Laptop GPU, NVIDIA driver 595.99.02. All accepted runs
explicitly confirmed NVIDIA OpenGL in Ogre's log and CUDA YOLO activity.
Each uses four x500 drones, 20 Hz lidar/flow sensors, a 640×640 30 Hz downward
camera on drone 1, and VisDrone YOLO11s at a 10 Hz CUDA inference cap.
Physics is the same 0.004 s step / real-time target 1 in both worlds.
Each run has a 30-second warm-up and a 60-second world-statistics interval.

| Run | Mean reported RTF | Effective sim/wall ratio | Camera frames/s (wall) | Mean GPU use* | Peak GPU memory* |
|---|---:|---:|---:|---:|---:|
| Existing Empty selection | 0.966 | 0.989 | 29.7 | 18.2% | 517 MiB |
| Aqaba, shadows off | 0.997 | 0.997 | 29.9 | 15.7% | 721 MiB |
| Aqaba, shadows on | 0.993 | 0.992 | 29.7 | 22.9% | 866 MiB |

RTF 1.0 means one simulated second per real second. Aqaba's default mean RTF is
**1.032× the existing Empty selection baseline**; the >=0.9 RTF and >=0.8×
baseline targets were met. Small differences above 1× are measurement variation
and do not establish that the larger map is inherently faster. Empty uses its
existing normal scene/default vehicle behavior; sensor and YOLO settings match.

GPU logs span warm-up and measurement; GPU use is their mean and memory is
their peak, including Gazebo and the live YOLO process. These are host-wide GPU
figures, not an isolated mesh-memory estimate. Raw stats, GPU logs, renderer and
YOLO evidence are in [measurements/](measurements/). Aqaba measurements match
scene metadata SHA256 `548b34061d645fd7f9134b579407c4fbf9e3b6381dbd1fe4bca5e16782f18d9d`.

**GUI FPS was not measured.** The benchmark runs the server and sensors
headlessly; RTF and camera delivery do not establish a 25 FPS interactive GUI.
The normal launcher keeps runtime shadows off by default. An earlier diagnostic
run accidentally used llvmpipe because the test harness omitted PRIME/GLX flags;
those numbers are excluded. The accepted harness uses `docker_sim_gpu_args.sh`.

## Checked assets and integration

- 56 clipped building parts from 55 mapped building ways; 24 road segments from
  23 highway ways. Street/footprint provenance remains distinct from modeled
  heights, façades, terrain, damage and vehicle placement.
- 463,825 instanced visual triangles; 15,430 per pickup; 235 material batches.
- Estimated decoded RGBA texture memory including mipmaps: **165.3 MiB**.
- Two stationary original pickups and two ordinary parked cars. Mounted props
  have no articulation, firing or ballistics.
- Local/offline model resources and source checksums verified. Rebuilding is
  separate from normal startup and uses the bundled source snapshot/materials.
- **20 map/asset tests passed** in the isolated authoring environment.
- **101 multi-drone tests passed** in the project's runtime environment. The
  authoring-only layout file runs separately; four asset tests overlap the counts.
- GUI `simStart.test.ts`, `worlds.test.ts` and server `tsc --noEmit`: passed.
- Live world-list API on an isolated port lists Aqaba once for Harmonic and
  excludes it from Classic. Launch arguments retain world, count, poses and pitch.
- Installed Harmonic SDF parser: **Valid**, using `SDF_PATH` for standalone model
  resolution. Runtime uses `GZ_SIM_RESOURCE_PATH`.
- Four-drone dry run preserves default poses, aligns home at
  `29.525025,35.00795,25.0` and excludes default scan-car injection.

## Final review fixes

The independent review found no Critical issues. Both Important findings were
reproduced with failing tests, corrected and verified with the green suites:

1. Roof parapets now have edge collision solids matching the visible cap, while
   leaving clear roof interiors usable. Export and spawn validation share them.
2. CRLF position files with blank lines now load the same poses in Bash as Python
   validates, for both two-column and three-column input.

Earlier visual QA also corrected tire face winding and added road/curb and roof
fixture collision coverage. Known minor: ordinary sedan spawn clearance is
conservative by 0.10 m per side compared with its physical collision mesh.

## Actual simulator images

- [Overview](screenshots/overview.png)
- [Pickup close-up](screenshots/pickup.png)
- [Street view](screenshots/street.png)
- [Actual drone-1 camera, 640×640](screenshots/drone-camera.png)

The overview/street/close-up are Ogre2 preview-camera renders with shadows on.
The drone frame comes from the actual configured drone-1 camera after a test-only
pose adjustment over a pickup, using the default shadows-off profile. No generated
concept image is presented as a simulator screenshot. The architectural appearance
and heights are modeled approximations; subjective realism remains for the user
to assess from these images.
