# WorldForge

Develop simulation scenes from one or more RTAB-Map databases. WorldForge builds a closed, textured OpenUSD stage
with physics colliders and measured/inferred face labels, then supports inspection, preview, measurement and comparison
of the saved scene.

## Convert a map

**Input:** one or more RTAB-Map databases recorded with RGB-D cameras.

**Command:** one step does the whole conversion.

```sh
./wf reconstruct map.db scene.usda
# Multiple recordings of the same place, in their own map frames
./wf reconstruct map.db scene.usda --add second.db --add third.db
```

**Output:** `scene.usda` and `scene_albedo.png`, its texture. Keep the two files in the same
directory.

**Use:** open `scene.usda` in Isaac Sim, or in any other OpenUSD application. Coordinates use the
common observation frame (the first map by default), in metres with z up. The stage holds:

| Prim | What it is |
|---|---|
| `/World/Scene` | The textured mesh that renders. Its faces are partitioned into the `observed` and `inferred` GeomSubsets of family `evidence`. |
| `/World/Collision` | An invisible static triangle-mesh collider (UsdPhysics) for the measured surfaces. |
| `/World/Ground` | An invisible collider for the floor plane, where the floor was not seen. |

`./wf reconstruct map.db scene.obj` writes the textured mesh as OBJ instead, with the faces grouped as
`observed` and `inferred`. OBJ carries no colliders.

### Get `wf`

Releases carry prebuilt programs for x86-64 and AArch64 Linux. They bring their own C runtime, so the
same file runs on any distribution of that architecture:

```sh
# one executable; it unpacks itself into ~/.cache/mcpp on first run
curl -fLo wf https://github.com/chiwei085/WorldForge/releases/latest/download/wf-<version>-linux-x86_64
chmod +x wf && ./wf --help

# or a directory with a ./wf launcher, unpacked wherever you like
tar -xzf wf-<version>-linux-x86_64.tar.gz && wf-<version>-linux-x86_64/wf --help
```

`wf-<version>-linux-<arch>.sha256` beside them lists their checksums; for AArch64 take the `aarch64`
files. To build it yourself, see [docs/development.md](docs/development.md).

### Options

The same observations and resolution feed reconstruction and its diagnostic commands. Sensor settings
describe the measurements; the resolution determines what geometry can be represented.

| Option | Default | Meaning |
|---|---|---|
| `--voxel` | 0.05 | Finest requested voxel size in metres. WF chooses larger cells where the measurements support less detail or the space is uniformly free. |
| `--depth-noise` | 0.002 | Depth std-dev at 1 m in metres, growing with depth squared, as for stereo and structured-light cameras (disparity noise / focal length / baseline). A property of the sensor: take it from the datasheet. |
| `--add` | | Another recording of the same place. Repeat to combine more recordings. Shared image features place all recordings in the first map's frame. |
| `--aligned` | off | The supplied recordings already share a coordinate frame. |
| `--depth-scale` | 1 | Shared rig calibration: factor on each camera's depth, in rig order (`1,0.94`). |
| `--max-depth` | none | Ignore depth beyond this many metres, for a sensor that reports phantom depths past its range. |
| `--source-config` | none | Optional metadata for recordings with different camera calibration or known poses. See [observation sources](docs/how-it-works.md#observation-sources). |
| `ceiling_m` / `--ceiling` | nearest seen | Ceiling z in metres where none was seen, for reconstruction and residual. |
| `--smooth` | off | Smooth voxel-scale steps in the rendered mesh. Colliders are not affected. |

The evidence field uses an adaptive octree. Near or well-resolved surfaces retain fine detail, distant
measurements use larger cells, and fully observed free regions can use much larger cells. Surface
evidence inside a cell is evaluated automatically, including small structures that its centre rays miss.
See [how it works](docs/how-it-works.md).

### Limits

- One horizontal floor: ramps and several storeys are not supported.
- RGB-D rigs only. Stereo rigs are rejected, and the noise model does not describe ToF or lidar.
- Automatic registration assumes gravity-aligned recordings with sufficient overlapping images. Drift inside a recording remains.
- Static scene model: moving objects can leave inconsistent surface evidence.
- Structures below their local measurement and voxel resolution may thicken or merge.
- The current topology and initial contour extraction use the finest lattice, stored compactly for free
  space. Very small requested voxels over large scenes can still be expensive.
- The scene is only as consistent as the map's poses and camera calibration. Views that disagree
  about where a surface is blur it or lose it.

## Develop a scene

The five commands return JSON on stdout; reconstruction progress goes to stderr. Inspection of an RTAB-Map
recording reads poses and camera calibration without decoding its images. `--deep` measures actual RGB-D availability.

```sh
./wf inspect map.db
./wf reconstruct map.db baseline.usda
./wf inspect baseline.usda
./wf preview baseline.usda baseline-preview/
./wf residual baseline.usda
./wf reconstruct map.db candidate.usda --smooth
./wf compare baseline.usda candidate.usda --output comparison/
```

USD commands use the real composed stage and require the OpenUSD Python bindings (`pip install usd-core`).
Set `WF_PYTHON` to a Python executable with those bindings if it is not `python3`. The WF executable owns the
interface and the headless CPU rendering and geometry analysis; no Isaac Sim is required. The reader supports
WorldForge's mesh, evidence and material schema, including composed transforms.

- `inspect scene.usda --region xmin,ymin,zmin,xmax,ymax,zmax` selects triangles whose bounds overlap the region.
  It reports geometry, surface areas, topology, evidence labels, examples of anomalies in world coordinates,
  source provenance and fusion statistics. Region counts describe the selected triangles, including their cut edges.
- `preview` writes an overview and six PNG modes per camera: unlit albedo, shaded geometry, metric-range depth,
  evidence (green measured, orange inferred), world normals and collision (blue, ground grey). The default cameras
  sample the recorded trajectories; old scenes without poses use exterior views. Use `--eye x,y,z --target x,y,z`
  to choose a specific camera, `--views other-preview/views.json` to repeat views, `--width` for image size and
  `--depth-max` for the depth visualization range in metres. Each output directory has a `views.json` manifest.
- `residual` evaluates the saved visual mesh against the source observations using the recorded calibrated poses;
  it never reconstructs the scene. `--every N` samples every Nth node of each recording. Local tolerance uses
  exported per-face precision. An external recording needs `--reference map.db --aligned` to confirm the common
  world frame; `--source-config` and `--depth-scale` describe its calibration/poses. For older USDs without
  provenance also supply `--voxel`. Residual measures observation consistency, not ground-truth accuracy.
- `compare` checks a common frame via provenance, or `--same-frame` when the caller confirms it. It reports
  geometry statistics and sampled depth differences using the same cameras. `--views` reuses a manifest,
  `--tolerance` sets the difference threshold in metres, `--output` writes both previews and delta images, and
  `--residual` evaluates both meshes against the baseline's source observations with a common tolerance and sample
  interval. The depth differences describe the visible surfaces in the sampled views, not a full 3-D distance field.

Reconstruction embeds source content fingerprints, resolved calibration and poses, engine identity, parameters,
representative cameras and fusion statistics in USD metadata. Source file paths are absolute; the original recordings
are needed only for residual evaluation. One disposable `.wf-fusion-cache` in the output directory stores the
latest fused evidence. A different ceiling or smoothing setting reuses it, while changed input content,
calibration, voxel size or engine invalidates it. Use `--no-cache` to bypass it. The cache is not part of the USD.

### More

| Purpose | Where |
|---|---|
| How the scene is built | [docs/how-it-works.md](docs/how-it-works.md) |
| Change the code, validate it and publish releases | [docs/development.md](docs/development.md) |
