# Aqaba reference district

New Gazebo Harmonic scenery based on a public ~407 × 399 m map extract around
Prince Mohammad Street, Aqaba, Jordan. Street centerlines and mapped building
outlines come from OpenStreetMap; heights, façades, terrain grading, damage and
vehicle placements are authored simulation content, not a reconstruction of
current conditions or a surveyed digital twin.

## Source and coordinates

- OSM: <https://api.openstreetmap.org/api/0.6/map?bbox=35.0064,29.5237,35.0106,29.5273>,
  acquired 2026-11-18; © OpenStreetMap contributors, ODbL 1.0.
- License/attribution: <https://www.openstreetmap.org/copyright>.
- `map.osm` preserves relevant ways, nodes and tags, without contributor metadata.
  55 building ways and 23 highway ways yield 56 clipped building parts and
  24 clipped road segments. Other POIs and unrelated features are intentionally
  excluded. `layout.json` retains source IDs and the sanitized snapshot SHA256.
- Spawn origin: latitude **29.525025**, longitude **35.007950**, nominal elevation
  **25 m AMSL**. Elevation is an authoring assumption, not a DEM measurement.
  ENU meters, east +X, north +Y, up +Z. Spawn ground is z=0.
- The default launch strip (x=-2 to 2, y=-2 to 14 m) excludes raised sidewalks.
  This keeps the drone landing gear from straddling a curb and tipping at spawn.
- Building heights absent from this snapshot are modeled at 2–5 floors, 3.2 m
  per floor. Geographic conversion uses WGS84 ECEF-to-ENU.
- Texture sources/checksums are listed in `materials.json`. Photographic
  materials are CC0 assets from Poly Haven; their individual download checksums
  were verified. <https://polyhaven.com/license>.
- `fighter/` (all Aqaba worlds): "terrorist"
  (<https://sketchfab.com/3d-models/terrorist-ccce1abd9086451da3bed9ec30c82c37>) by
  DJMaesen (<https://sketchfab.com/bumstrum>), CC-BY-4.0, baked to a static idle pose.
- `s400/` (`aqaba_small` only): "S400 Trioumf Radar"
  (<https://sketchfab.com/3d-models/s400-trioumf-radar-9446194719de47ee849117b29dadbba4>) by
  HWHNL (<https://sketchfab.com/HWHNL>), **CC-BY-NC-4.0: non-commercial use only**.
  Baked mast-up; textures downscaled to 1024² JPG.
- `s400_launcher/` (`aqaba_small` only): "S-400 Triumf SAM system"
  (<https://sketchfab.com/3d-models/s-400-triumf-sam-system-1a109bdd906149249dce0a18cdfbe708>) by
  42manako (<https://sketchfab.com/42manako>), **CC-BY-NC-4.0: non-commercial use only**.
  Tubes-up pose; textures downscaled to 1024² JPG.
- `soldier/` (`aqaba_small` only): "Soldier Full Tactical Gear"
  (<https://sketchfab.com/3d-models/soldier-full-tactical-gear-850593a8c7114c188395ba1849a66eb9>) by
  DanlyVostok (<https://sketchfab.com/1799danly>), CC-BY-4.0. Baked idle pose, decimated to 20%;
  albedo 1024², normal 512² JPG; eyes dropped (behind opaque sunglasses).

## Rebuild

Install `requirements.txt` in an isolated authoring environment. Runtime does not
need these packages. Preparation was checked with Python 3.12, Shapely 2.2.0 and
Pillow 10.2.0. Mesh authoring uses Blender 4.5.16 LTS (portable official Linux
distribution, SHA256 verified against Blender's published checksum).

From `general_infrastructure/`:

```bash
python multidrone/harmonic/prepare_aqaba.py \
  multidrone/harmonic/worlds/aqaba_source/map.osm \
  multidrone/harmonic/worlds/aqaba_source/layout.json
blender -b --factory-startup --python-exit-code 1 \
  --python multidrone/harmonic/author_aqaba.py
```

Local source textures and the normalized layout make rebuilding independent of
map changes or asset downloads. Normal simulator startup uses exported assets.

The original double-cab pickup meshes include separate body panels, open beds,
glazing, mirrors, tires/tread, wheels and fixed mounted props. Exported collision
meshes are deliberately simpler than the visual meshes. Shared photographed
materials use 1K maps; the baked terrain/contact-shading map is 2K. Procedural
paint and tinted plaster derivatives are reproducible from the bundled sources.

### Small-map street props

`aqaba_small` adds 60 original, low-poly neighborhood props: ten street lamps,
six benches, six bins, five utility cabinets, twelve desert-plant containers,
seven delivery-crate stacks, five pallet stacks, four pairs of storage drums,
three wheeled dumpsters and two cable spools. Placement is authored, not
surveyed. Props share the existing materials, add no textures or downloads, and
are batched into the district model (17,244 additional triangles, nine material
batches). Lamps are unlit daytime fixtures, not additional rendering lights.
Their collision bounds are exported both to Gazebo and the spawn validator.
Roads, the reserved launch strip and existing actors remain clear.

Rebuild the small world from its bundled layout:

```bash
blender -b --factory-startup --python-exit-code 1 \
  --python multidrone/harmonic/author_aqaba.py -- \
  --world aqaba_small \
  --layout multidrone/harmonic/worlds/aqaba_source/layout_small.json
```

The `props` list in `layout_small.json` uses the cropped world's ENU frame:
`pose` is `[x, y, z, 0, 0, yaw]`, in metres and radians, with z at the support
surface (0 for sand, 0.14 for the sidewalk). Only yaw rotation is supported.
The full `aqaba` layout has no such props and is unchanged.

Re-cropping with `prepare_aqaba.py --crop 64 --height-scale 0.5 --sky --spawn
74.11 -14.73 layout.json layout_small.json` overwrites authored edits. If doing so,
retain the `props` list, remove building `1269969578` again (the open lot between
the spawn and the air defenses), and re-bake the ground with
`prepare_aqaba.bake_ground` before exporting.

## Use

```bash
./runSimNoeticMulti.sh --sim=harmonic --world=aqaba --num=4
```

In the matching GUI choose **Harmonic → Aqaba reference district**. Default
multi-drone rendering has runtime shadows disabled; use
`CATSWARM_GZ_SHADOWS=1` for the additional shadow pass. Keep camera/sensor rates
explicit when comparing performance. The normal launcher uses the project's
existing CUDA YOLO environment when available.

The host launcher validates the actual default/custom spawn poses before its
cleanup step. If a custom pose is obstructed, choose a clear point or an altitude
above the obstacle; it does not silently move a drone. `PX4_HOME_LAT/LON/ALT`
must match the bundled origin if supplied explicitly.

## Verified result

See [validation.md](validation.md) for measured four-drone performance, test
results, reconstruction limits and the independent review fixes.

- [Map overview](screenshots/overview.png)
- [Pickup close-up](screenshots/pickup.png)
- [Actual drone camera](screenshots/drone-camera.png)
