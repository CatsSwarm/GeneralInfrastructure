# Aqaba reference district — Gazebo world design

Date: 2026-11-18
Status: approved by the user on 2026-11-18 ("that works for me")

## Intent

Build a new, realistic and presentable urban Gazebo world for the CatSwarm
drone project. The user wants the drones eventually to scan the area and find
pickup trucks, including trucks with visual mounted-machine-gun props. They
explicitly rejected the existing Gaza world for its poor visual realism and
delegated the choice of a real reference location.

This is one world and its launcher/GUI integration, with substantial asset work.
The principal acceptance criterion is believable imagery from a drone camera,
alongside usable multi-drone simulation performance.

## Approach and choices

Two approaches were presented:

1. **Real street/building layout with authored textured assets:** retains actual
   urban proportions while allowing controlled mesh, material and collision
   costs. Individual building appearance must be approximated without photos.
2. **Imported photogrammetry:** can preserve real appearance, but a suitable
   redistributable scan is unverified, meshes can be expensive, and reconstructed
   vehicles frequently have poor geometry.

Use approach 1, proposed by the builder and accepted with this design. The user
delegated site selection and approved the Aqaba proposal on 2026-11-18.

### Reference location and evidence

- Site: approximately 400 × 400 m in central Aqaba, Jordan, around Prince
  Mohammad Street and adjoining residential streets.
- Reference center: WGS84 latitude 29.5255, longitude 35.0085.
- Inspected bounds: west 35.0064, south 29.5237, east 35.0106, north 29.5273.
- Public OSM map extract successfully retrieved on 2026-11-18:
  <https://api.openstreetmap.org/api/0.6/map?bbox=35.0064,29.5237,35.0106,29.5273>
- The extract contains 55 building ways and 23 highway ways. These are source
  counts, before geometric clipping and filtering; connected ways can extend
  outside the requested bounds. No building has a height or levels tag.
- Preserve mapped road centerlines and mapped building outlines, clipped to the
  chosen patch. Do not describe the result as an exact building-by-building scan.
- Heights, façades, any unmapped infill, damage, props and vehicle placement are
  authored simulation content. Record that distinction in the world's README.
- Snapshot the required geometry with its source date and ODbL attribution;
  launch must work offline. Strip contributor/user metadata from the packaged
  geometry. Keep OSM IDs to trace layout provenance.

## Visible result

Use warm, neutral daylight and a restrained dusty concrete/plaster palette.
The district should look inhabited and subsequently damaged rather than like
identical blocks scattered on a flat plane.

- Varied low/mid-rise, flat-roof buildings: parapets, inset windows/doors,
  balconies where appropriate, roof access structures, water tanks, pipes and
  occasional air-conditioning units. Ground-floor shutters and small shopfronts.
- Real road bends, junctions and narrow side streets; raised curbs, sidewalk
  segments, worn asphalt, sand at edges and modest street furniture.
- Mix intact, weathered and damaged buildings. A small number of localized
  partial collapses have exposed slabs, irregular silhouettes and static rubble.
  Variation must include geometry, not only a dark stain painted on a box.
- Photographic tiling materials for concrete, plaster, asphalt, sand and rubble,
  with normal/roughness detail where supported. Explicit UV scale and material
  variation prevent obvious repetition. Poly Haven assets are available under
  CC0: <https://polyhaven.com/license>. Verify each chosen asset at acquisition.
- Two realistic stationary pickups in distinct positions. Use an original,
  unbranded double-cab design with an open bed, curved body panels, wheel arches,
  tires, mirrors, glazing, grille and lights. Share geometry between paint variants.
  Model mounted-machine-gun silhouettes as inert visual props attached to the bed.
- A few parked ordinary cars and modest clutter give the district context.
  Choose their exact count and positions during composition and mesh-budget review.
- The pickup bed and cab must remain legible in top-down and oblique views. Use
  different natural backgrounds without artificial target markings.

Conceptual composition (actual streets follow the OSM data):

```text
              adjoining roofscape / low-detail edge buildings
          intact blocks        worn and partly damaged blocks
               \                  / narrow side streets
                real mapped road network
          parked vehicles      rubble / vacant corner
                    open drone starting area
```

## Scope and exclusions

Deliver the scene, local assets/source provenance, reproducible authoring inputs,
GUI selection, launcher wiring, relevant checks, screenshots and measurements.
Camera-based truck detection is the future use case; this change does not add
detector training, flight-search logic, tracking or weapons behavior. The mounted
props have no actuation, firing or ballistic simulation. Scenery and pickups are
static; there is no traffic/pedestrian simulation or dynamic destruction.

The existing Gaza scene is not the art or layout base. Its current uncommitted
files are existing user work. Reuse the simulator's working launcher, camera and
resource-path infrastructure where appropriate; add a separate `aqaba` world.

## Geometry, coordinates and spawning

- Use meters, Gazebo ENU, +X east, +Y north, +Z up.
- Save the source bounds and map-to-local transform in the world metadata.
- Choose an open paved patch after layout inspection as the local spawn origin;
  its derived latitude/longitude must match both SDF spherical coordinates and
  PX4 home. The reference center above need not become the spawn origin.
- Keep the usable ground around spawn at z=0. Preserve the existing position-file
  semantics, including default drone z=0.83, without silently shifting user poses.
- Accommodate the existing default positions and four-drone smoke-test positions
  in an unobstructed start area. Check custom positions against obstacles and
  terrain before starting, with an actionable error if a position is invalid.
- Terrain is a simplified gently graded surface, not surveyed reconstruction.
  Use documented authoring elevation values consistently for terrain, buildings,
  roads and PX4 home; do not claim unverified absolute terrain accuracy.
- Detailed visuals have independent simple collision geometry. Use building
  footprint solids or a few convex pieces, road/terrain collision surfaces and
  simplified parked-car bodies. Rubble collision is grouped rather than per stone.
  Collision should agree with prominent visible roof/wall shapes, including damage.

## Performance and rendering

Verified host: NVIDIA RTX A1000 6 GB Laptop GPU. The `px4-harmonic-sim:latest`
Docker image is installed. Actual available GPU power and competing workloads
are not yet measured.

- Gazebo Harmonic / Ogre2; no simulator migration or image rebuild is required
  merely to add local world assets.
- Target initial scene budget: at most 500,000 rendered triangles including
  trucks and background props, with about 15,000–35,000 triangles per pickup.
  These are authoring limits, not claims that triangle count alone predicts speed.
- Shared 1K/2K texture sets; aim below 256 MiB estimated uncompressed texture
  memory including mipmaps. Record material batches as well as mesh counts.
- Merge static geometry by material and spatial block; keep enough partitioning
  for view culling. Avoid separate visuals/materials for every window or stone.
- One directional sun; local baked contact shading/ambient occlusion supplies
  depth even with runtime shadows disabled. The existing `CATSWARM_GZ_SHADOWS`
  setting remains the runtime override; default multi-drone checks use shadows
  off, with an additional shadows-on visual/performance sample.
- No particle smoke, screen-space heavy effects or many dynamic lights.
- Start with a four-drone, existing-default-sensor test and drone-1 camera enabled.
  Compare against the empty world with identical resolution, sensor rates and
  YOLO setting. Target mean real-time factor >=0.9 and no more than 20% slowdown
  relative to that baseline; report achievable figures rather than promising them.
- Target at least 25 GUI FPS at 1280×720 while running that scenario. If FPS cannot
  be instrumented, report it as unmeasured rather than infer it from server RTF.
- Optimize excessive materials, texture cost and offscreen geometry before
  reducing truck fidelity. Do not silently lower existing camera rates/resolution
  or physics settings to make the benchmark look better.

## Integration and affected files

World key: `aqaba`; GUI label: `Aqaba reference district`.

In `general_infrastructure/`:

- Add `multidrone/harmonic/worlds/aqaba.sdf` and namespaced `aqaba_*` local models.
- Keep new source data, authoring code and attribution adjacent to the scene,
  following existing directory conventions. Do not create a general map platform.
- `runSimHarmonicMulti.sh`: allow/help text for the world and any narrowly needed
  spawn validation. Its existing whole-`multidrone` Docker mount carries assets.
- `multidrone/harmonic/sitl_multiple_run_gz.sh`: load the new world, set matching
  home coordinates and skip the default scan-car/drive-circle injection for it.
  The new world has its own parked vehicles.
- Relevant existing launcher tests plus focused new map/asset validation.
- Harmonic README, world README/provenance and UPDATES.

In the separate `GUI/` component:

- `server/src/simStart.ts`: Harmonic whitelist/listing and Classic rejection.
- `server/src/worlds.ts`: virtual-world validation.
- Their existing tests: listing, valid Harmonic launch, Classic rejection and
  preserved command arguments. Inspect `server/src/index.ts` integration; the
  client already consumes the server world list, so no new selector is required.
- Corresponding user-facing documentation/update entry.

Planned command from `general_infrastructure/`:

```bash
./runSimNoeticMulti.sh --sim=harmonic --world=aqaba --num=4
```

## Verification and visual acceptance

1. Validate SDF with the installed Harmonic parser and resolve every mesh/texture
   reference offline; inspect the server log for missing resources/plugins.
2. Focused geometry checks cover the geographic transform, footprint/road bounds,
   nondegenerate outward-facing mesh geometry and safe default spawn clearance.
   Use fixed fixtures, not a live OSM request in tests.
3. Check two independently named pickup instances, mesh/texture budgets, stable
   generated outputs and asset attribution. A successful XML parse is insufficient.
4. Run affected launcher/GUI tests and their required type/build checks.
5. Load the actual world with drones. Inspect an overview, oblique street/rooftop
   view, close pickup view and downward drone-camera frame. Check for floating
   cars, roofs showing through, reversed normals, texture stretching, z-fighting,
   missing shadows/contact depth and obviously repeated façades.
6. Record warm-up and a fixed 60-second baseline/world performance sample with
   the same settings. Include drone count, camera settings, YOLO state, shadows,
   RTF, GPU memory and measured GUI FPS if available.
7. Present in-simulator screenshots for user assessment. Technical checks cannot
   establish that the subjective realism requirement has been met.

## Builder discretion and unresolved items

The builder chooses specific surface assets, façade variants, model topology,
small prop counts, damage placement and the exact clear spawn origin. Source
licenses and visual quality must be checked as part of asset selection. A local
asset-authoring tool may be used, but its source/export recipe must be retained;
Blender was not found on the host during reconnaissance.

The user approved this site/design. No further user decision is currently needed
to plan the first version. Any failure to meet
the measured quality/performance targets must be reported with evidence.

## Design workflow

- [x] Inspect existing map, launcher, GUI integration and hardware.
- [x] Establish intended use and present reconstruction approaches.
- [x] Choose and verify a public reference-area map extract.
- [x] Write proposed design.
- [x] Complete independent builder review (no material unanswered questions).
- [x] Obtain user approval of design (2026-11-18).
- [x] Write implementation plan: [Aqaba implementation plan](../plans/2026-11-18-aqaba-district-gazebo.md).
