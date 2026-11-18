# Aqaba Reference District Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans for native execution, or the available subagent-driven-development workflow if the user chooses delegated execution. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Deliver a new, realistic Aqaba-layout urban Gazebo world with two detailed pickups, ready for drone-camera viewing and later vehicle-search work.

**Architecture:** Freeze a small public OSM layout, author optimized textured static meshes, and package the exported world locally for Gazebo Harmonic. Extend the existing shell launcher and server-provided GUI world list. Keep asset authoring offline from simulator startup; use the existing drone, camera and YOLO infrastructure.

**Tech Stack:** Gazebo Harmonic/Ogre2, SDF 1.9, Python 3, portable Blender 4.5 LTS for asset authoring, Pillow, authoring-only Shapely 2.x, Bash, existing TypeScript/assert server tests.

**Spec:** `general_infrastructure/docs/superpowers/specs/2026-11-18-aqaba-district-gazebo-design.md` (approved 2026-11-18).

## Global Constraints

- Site bounds W/S/E/N: `35.0064, 29.5237, 35.0106, 29.5273`; reference center `29.5255, 35.0085`; approximately 400 × 400 m.
- Real roads/outlines; authored heights, façades, damage and vehicle placements. OSM source contains 55 building ways and 23 highway ways before clipping, with no heights.
- New key `aqaba`, label `Aqaba reference district`, SDF `multidrone/harmonic/worlds/aqaba.sdf`, model names prefixed `aqaba_`.
- Two stationary original double-cab pickups with inert mounted-gun visual props; static scenery and decorative ordinary vehicles.
- Maximum 500,000 rendered scene triangles; approximately 15,000–35,000 per pickup; shared 1K/2K textures; target texture memory below 256 MiB including mipmaps.
- ENU meters, +X east/+Y north/+Z up; spawn ground z=0; default drone z=0.83. Match world/PX4 home to the chosen clear spawn origin.
- Preserve existing sensor settings: lidar/flow 20 Hz and enabled drone-1 VIO camera 640×640 at 30 Hz, with 60° horizontal FOV. Retain the shadow override and sensor-rate environment options.
- Four-drone targets: mean RTF >=0.9 and no more than 20% slowdown against a matching empty-world baseline; GUI target >=25 FPS at 1280×720. Measure rather than assert success from polygon budgets.
- All runtime assets local; keep source provenance and licenses, authoring recipes and geographic metadata. No runtime network downloads or Blender/Shapely dependency.
- Existing uncommitted Harmonic, Gaza, GUI and YOLO work belongs to the user. Re-read shared files immediately before edits. Keep this work's diff separate; no commit/push without the project's explicit approval workflow.
- Use `using-git-worktrees` when execution begins. The required Harmonic backend and GUI changes currently include uncommitted/untracked files: preserve an explicit working snapshot when preparing isolation, rather than assuming HEAD contains those dependencies. Do not reset, stash away, or commit unrelated work.

## Review Focus

1. Incomplete OSM ways, concave footprints and crop-edge geometry: fail on missing references and preserve valid clipped polygons, not rectangles that cover roads (Task 1).
2. Exported materials, normals, units and collisions: models must render correctly in Ogre2, stand on the ground, and resolve textures without internet (Task 2).
3. Bad/custom spawn files, short position lists and conflicting home overrides: reject invalid Aqaba starts before host launcher cleanup; retain documented fallback poses (Task 3).
4. GUI/backend consistency: Aqaba is listed once for Harmonic, rejected for Classic, and passes exact launch arguments (Task 4).
5. Apparent benchmark wins from disabled sensors, stale YOLO state or software rendering: identical workloads and renderer evidence are mandatory; missing metrics remain unmeasured (Task 5).

## Files and boundaries

All paths below are relative to the workspace root unless otherwise indicated.

| File(s) | Responsibility |
|---|---|
| `general_infrastructure/multidrone/harmonic/worlds/aqaba_source/{map.osm,layout.json,materials.json,README.md,requirements.txt}` | Sanitized source snapshot, normalized geometry, asset origins/checksums/licenses, authoring instructions/dependencies |
| `general_infrastructure/multidrone/harmonic/aqaba_layout.py` | Stdlib-only geographic transform, generated scene-metadata loading, spawn validation CLI |
| `general_infrastructure/multidrone/harmonic/prepare_aqaba.py` | Offline OSM normalization and polygon/road clipping using authoring-only Shapely |
| `general_infrastructure/multidrone/harmonic/author_aqaba.py` | Blender scene construction, mesh/material export, SDF/collision/scene-metadata emission |
| `general_infrastructure/multidrone/harmonic/worlds/{aqaba.sdf,aqaba_scene.json}` | Runtime world and its matching origin/collision/resource metadata |
| `general_infrastructure/multidrone/harmonic/worlds/models/aqaba_*/` | Exported models, meshes and shared material resources |
| `general_infrastructure/multidrone/tests/{test_aqaba_layout.py,test_aqaba_assets.py}` | Geometry/spawn and offline asset checks |
| `general_infrastructure/runSimHarmonicMulti.sh`, `multidrone/harmonic/sitl_multiple_run_gz.sh`, existing launcher tests | Startup, origin and default-car exclusion |
| `GUI/server/src/{simStart.ts,worlds.ts,simStart.test.ts,worlds.test.ts}` | Existing selector/listing/validation integration |
| Harmonic README, component README/UPDATES, `worlds/aqaba_source/validation.md` | Usage, measured results, screenshot references and reconstruction limits |

## Task 1: Freeze and normalize the real reference layout

**Files:** source bundle, `aqaba_layout.py`, `prepare_aqaba.py`, `test_aqaba_layout.py`.

**Interfaces:**
- `geodetic_to_enu(lat: float, lon: float, alt: float, origin: tuple[float, float, float]) -> tuple[float, float, float]` in `aqaba_layout.py`, using the standard WGS84 ECEF-to-ENU transform.
- `prepare_map(osm_path: Path, output_path: Path) -> dict` in `prepare_aqaba.py`.
- `layout.json`: `source` URL/date/license, `bounds_wgs84`, `origin` (`lat`, `lon`, `alt_amsl`), `buildings` (`osm_id`, `polygon`, `height_m`, `variant`), `roads` (`osm_id`, `points`, `width_m`), `spawn_area` polygon. Coordinates are local meters; polygons omit the duplicate closing vertex.

- [ ] Add offline fixture assertions in `test_aqaba_layout.py`:
  ```python
  assert geodetic_to_enu(*origin, origin) == pytest.approx((0, 0, 0), abs=1e-7)
  assert geodetic_to_enu(origin[0], origin[1] + .001, origin[2], origin)[0] > 0
  assert geodetic_to_enu(origin[0] + .001, origin[1], origin[2], origin)[1] > 0
  ```
  Test a concave L-shaped footprint (area 7 m² before clipping), a boundary-crossing footprint, a duplicate-node/degenerate ring and a way with a missing node. Assert retained shape/area and bounds; missing references produce an identified `ValueError`, never invented coordinates. Use a missing/nonfinite origin case for the trust boundary.
- [ ] Run `../venv/bin/python -m pytest multidrone/tests/test_aqaba_layout.py -q` from `general_infrastructure/`; confirm the new tests fail for missing behavior.
- [ ] Fetch the verified OSM bounding-box endpoint once. Retain only required geometry/tags/IDs and attribution, removing contributor metadata; save `map.osm`. Record SHA256 and acquisition date. Acquire named CC0 photographic asphalt/plaster/concrete/sand/rubble material files with explicit license/source/checksum records; keep original source downloads outside runtime model search paths. Download into temporary files and rename after validation.
- [ ] Implement `prepare_map` with Shapely clipping/make-valid/triangulation support rather than a homegrown polygon engine. Reject required incomplete geometry; explicitly account for any omitted non-building map features. Install Shapely only in a dedicated authoring environment and record the working version in `requirements.txt`.
- [ ] Choose a genuinely open paved location after inspecting the normalized layout. Reserve clearance for default poses `(0,0)`, `(0,3)`, `(0,6)`, `(0,9)` and the existing no-position fallback through `(0,12)`. Set the source-derived origin accordingly; use documented nominal elevation/terrain values rather than inventing surveyed heights. Assign deterministic varied heights/appearance tags to footprints that lack them.
- [ ] Implement the pure geographic transform and produce `layout.json`. Run the Task 1 test command successfully; inspect an authoring-only top-down plot for crossed roads, clipping artifacts and spawn clearance. Record the chosen origin in source documentation.

## Task 2: Author and export the complete district and vehicle assets

**Files:** `author_aqaba.py`, source materials/README, `worlds/aqaba.sdf`, `worlds/aqaba_scene.json`, `worlds/models/aqaba_*/`, `test_aqaba_assets.py`.

**Interfaces:**
- Consumes Task 1 `layout.json` and source material manifest.
- `build_scene(layout_path: Path, source_dir: Path, output_dir: Path) -> dict` in `author_aqaba.py`, called from Blender background mode with arguments after `--`.
- `aqaba_scene.json`: `origin`, `bounds_enu` `[xmin,ymin,xmax,ymax]`, `ground` plane (`slope_x`, `slope_y`, `offset_z`), `colliders` (`name`, `polygon`, `z_min`, `z_max`), `pickups` (`name`, `model`, `pose` XYZ/RPY), `resources` local relative paths, and `budgets` triangle/material/decoded-texture counts. Exported collision geometry and metadata come from the same scene objects.
- SDF pickup instance names: `aqaba_pickup_1`, `aqaba_pickup_2`; each is a separately posed static instance, sharing underlying mesh resources where possible.

- [ ] Add offline asset tests that fail until exports exist. Resolve every SDF/mesh material dependency recursively inside packaged resource roots; reject remote URIs and missing files. Assert exactly the two named pickups, matching SDF/metadata origin, finite bounds/normals, nonzero triangle areas, texture dimensions <=2048, instanced scene triangles <=500,000 and decoded texture bytes with mipmaps <256×1024². Count model instances, not just unique mesh files.
- [ ] Run `../venv/bin/python -m pytest multidrone/tests/test_aqaba_assets.py -q`; confirm the missing-artifact failures.
- [ ] Obtain a portable Blender 4.5 LTS binary under `/tmp/opencode` (record the exact patch version). Implement the reproducible authoring script. Use mesh surfaces with sensible smooth/hard normals, proper UVs and material batches; do not make a generic geometry framework or reuse the rejected Gaza building/vehicle generator.
- [ ] Construct the original double-cab pickup with curved panels/wheel arches, recessed glazing, tires, mirrors, grille, lights and an open bed; attach inert mounted-gun silhouettes. Use two paint variants and real meter proportions. Maintain 15k–35k triangles per complete pickup without padding geometry to meet a count. Export a pickup and one representative building early and inspect them in Ogre2 before multiplying assets.
- [ ] Build the district from the normalized footprints: varied façades and roofs, genuine inset openings, roof details, raised curbs, connected road junctions, textured sand/ground and a few parked ordinary vehicles. Author localized slab breaks/partial collapses and irregular rubble. Ground all props on the common terrain model; keep the reserved starting area clear.
- [ ] Bake static contact/AO detail into texture resources, preserving normal and roughness maps. Use one sun, no particle effects; honor the existing runtime shadow setting. Group static mesh exports by spatial block and material. Use meter-scale Collada meshes (supported by the installed Ogre2 stack), explicit SDF PBR bindings and relative/local textures. Do not export unsupported Blender shader graphs as if Gazebo could render them.
- [ ] Emit SDF world, local model configurations and collision metadata together, writing only new `aqaba*` artifacts after a successful staged build. Simplified collisions must follow prominent damage/roof changes; check mesh winding and UV scale. Verify repeat generation is deterministic, excluding explicit source timestamps.
- [ ] Run Task 2 tests to pass. Parse SDF inside the installed image with the resource path mounted:
  ```bash
  docker run --rm --entrypoint bash -v "$PWD/multidrone:/catswarm/multidrone:ro" \
    -e GZ_SIM_RESOURCE_PATH=/catswarm/multidrone/harmonic/worlds/models \
    px4-harmonic-sim:latest -lc 'gz sdf -k /catswarm/multidrone/harmonic/worlds/aqaba.sdf'
  ```
  Resolve every error and verify the actual Gazebo render for missing textures, stretched façades and floating vehicles. Save real renderer views; an authoring-tool preview alone does not establish compatibility.

## Task 3: Launch the map with aligned home and valid drone positions

**Files:** `aqaba_layout.py`, `runSimHarmonicMulti.sh`, `sitl_multiple_run_gz.sh`, `test_aqaba_layout.py`, `test_runsim_harmonic.py`, `test_sim_backend_switch.py` where relevant.

**Interfaces:**
- `validate_positions(positions_path: Path | None, num_drones: int, scene_path: Path) -> None` in `aqaba_layout.py`; raises `ValueError` with the offending line/drone/obstacle or missing resource. Stdlib only.
- CLI: `python3 aqaba_layout.py --scene PATH --positions PATH --num N`; exits 0 on valid placement and 2 with an actionable diagnostic on invalid input.
- Consumes Task 2 collision/ground/resource metadata; shell home values are loaded from its `origin` using stdlib JSON parsing, never hard-coded a second time.

- [ ] Extend tests for two-column default z=0.83, whitespace/comments, explicit safe altitude above a roof, missing file, nonfinite value, malformed row, terrain intersection and building/car/rubble contact. Check a 0.6 m horizontal drone footprint and 0.2 m vertical half-height; errors identify the affected drone. Check boundary clearance and overlapping drone envelopes. Match the launcher's fallback `(0,3*(index+1),0.83)` for missing rows and validate only the poses actually used.
- [ ] Add stub-Docker launcher tests showing invalid Aqaba placement or conflicting `PX4_HOME_*` values exits before `docker rm`, `docker run`, `xhost` or YOLO start. Add a dry-run assertion for `world=aqaba`, four unchanged drone poses and no default scan-car/drive-circle startup for this world. Preserve existing-world behavior in current tests.
- [ ] Run the focused new tests and confirm missing-behavior failures.
- [ ] Implement validation and finite home-value checks for Aqaba before the host launcher's cleanup/trap. Use collision metadata, including polygon-edge distance, so concave building courtyards are not indiscriminately blocked by a huge bounding box. Keep legitimate user-supplied elevations; never relocate a bad pose silently.
- [ ] Add `aqaba` to host help/allowlist. Set matching PX4 home for the container launch; accept matching explicit overrides and reject conflicts with world metadata. Extend the custom-world/default-car guard in `sitl_multiple_run_gz.sh` so Aqaba uses only its bundled vehicles. Keep current YOLO launcher changes intact.
- [ ] Run:
  ```bash
  bash -n runSimHarmonicMulti.sh multidrone/harmonic/sitl_multiple_run_gz.sh
  ../venv/bin/python -m pytest multidrone/tests/test_aqaba_layout.py multidrone/tests/test_aqaba_assets.py multidrone/tests/test_runsim_harmonic.py multidrone/tests/test_sim_backend_switch.py -q
  CATSWARM_GZ_DRY_RUN=1 bash multidrone/harmonic/sitl_multiple_run_gz.sh -w aqaba -n 4 -p multidrone/positions.txt
  ```
  Expect all selected tests to pass and the exact four default poses. If a baseline test already fails from unrelated work, identify it before edits rather than masking it.

## Task 4: Expose Aqaba through the existing GUI world selector

**Files:** `GUI/server/src/simStart.ts`, `worlds.ts`, their existing tests, GUI README/UPDATES. Inspect `server/src/index.ts`; its list composition already reads these exports.

**Interfaces:** Existing `HARMONIC_WORLDS`, `HARMONIC_EXTRA_WORLDS`, `VIRTUAL_WORLDS`, `validateWorldForBackend`, `validateWorld`, `simStartCommand`; no new client interface.

- [ ] Add assertions to the existing test files:
  ```ts
  assert.strictEqual(validateWorldForBackend('aqaba', 'harmonic'), null);
  assert.ok(validateWorldForBackend('aqaba', 'classic')?.includes('Harmonic'));
  assert.strictEqual(validateWorld('aqaba', tmp), null);
  assert.deepStrictEqual(HARMONIC_EXTRA_WORLDS.filter(w => w.name === 'aqaba'),
    [{name: 'aqaba', label: 'Aqaba reference district'}]);
  assert.strictEqual(simStartCommand('/run.sh', '/pos.txt', 4, 'aqaba', true, -90, 10, 'harmonic'),
    "'/run.sh' --sim=harmonic --num 4 --file '/pos.txt' --world 'aqaba' --vio-cam=1 --vio-pitch=-90");
  ```
  Add imports to the file owning each assertion; do not duplicate unrelated fixtures.
- [ ] From `GUI/server`, run `./node_modules/.bin/ts-node src/simStart.test.ts` and `./node_modules/.bin/ts-node src/worlds.test.ts`; confirm the new world assertions fail.
- [ ] Update the three existing sets/lists and Classic-only error branch; update the supported-world error text. Leave server/client list composition intact if the new entry flows through it as inspected.
- [ ] Re-run both test commands and `./node_modules/.bin/tsc --noEmit`; expect success. Check `/api/sim/worlds?backend=harmonic` lists Aqaba once and the Classic list excludes it. Confirm the UI choice passes the existing backend/world arguments.

## Task 5: Validate real images and measured simulator performance

**Files:** source `README.md`, `validation.md`, selected screenshot files, Harmonic README, component UPDATES; asset refinements only when an observed issue justifies them.

**Interfaces:** Task 3 launch command, Task 4 selection, existing `catswarm/drone_1/vio_cam`, Gazebo world statistics and NVIDIA host metrics.

- [ ] Record running simulations/processes first. For verification, use a test-owned container/transport partition where possible, or coordinate an occupied interactive simulator before invoking the launcher that removes existing containers. Preserve shared state and capture the precise invocation/environment in `/tmp/opencode` logs.
- [ ] Run the empty baseline and Aqaba with four drones, 20 Hz lidar/flow, drone-1 camera at 640×640/30 Hz, shadows off and the same YOLO-on setting/weights. Verify these settings from generated drone SDFs and active topics, not environment labels alone. Establish renderer evidence from EGL/Ogre logs and NVIDIA GPU usage; software rasterization is not an acceptable performance proof.
- [ ] After a fixed 30-second warm-up, capture 60 seconds of `/world/<world>/stats` and `nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used,power.draw --format=csv -l 1`. Report mean RTF, the ratio to the empty baseline, GPU memory/power and GUI FPS at 1280×720 if instrumentable. Target RTF >=0.9, ratio >=0.8 and GUI >=25 FPS; document a failed target accurately. Repeat with shadows on for a clearly labeled additional sample.
- [ ] Capture in-Gazebo overview, street/roof oblique, pickup close-up and actual downward drone-camera frames. Use a test-only elevated drone/camera pose for imagery if required, never a new flight-search controller. Verify terrain/collision alignment, exposed interior surfaces, material resolution, recognizable truck proportions and the absence of repeated-box scenery. Correct visible faults before presenting the final screenshots.
- [ ] If budgets/performance miss targets, profile material batches/visible geometry and reduce hidden detail/texture duplication first. Keep workload settings constant. Repeat only affected checks/measurements after changes; do not claim a target from a different workload.
- [ ] Document launch command, GUI selection, origin/nominal terrain assumptions, source licenses, authoring version/commands, exact measurement settings/results, screenshot paths and any remaining visual limitations. Confirm offline launch after packaging local assets.
- [ ] Run the affected Python suite from Task 3, GUI tests/typecheck from Task 4, and final SDF/resource checks on the final exports. Inspect scoped diffs against the preserved working snapshot. Follow verification-before-completion and request one whole-change review before reporting results; no auto-commit.

## Plan self-review

- [x] Every approved design section maps to a task, including imagery/performance evidence and GUI selection.
- [x] Authoring dependencies are separated from runtime; each producer's metadata fields and consumers agree.
- [x] Review Focus cases have an owning test or measured runtime check.
- [x] Existing uncommitted/backend work, host cleanup side effects and sensor defaults are accounted for.
- [x] Source/asset choices explicitly delegated to the builder remain builder choices, not extra user decisions.
- [ ] User review and execution-method selection.
