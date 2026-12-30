# Commands and options

Commands print JSON on stdout; reconstruction progress goes to stderr.

## Options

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
| `--source-config` | none | Optional metadata for recordings with different camera calibration or known poses. See [observation sources](how-it-works.md#observation-sources). |
| `ceiling_m` / `--ceiling` | nearest seen | Ceiling z in metres where none was seen, for reconstruction and residual. |

## Inspecting, previewing and comparing

USD commands read the composed stage, so edits made in other layers count. They take `.usda`, `.usdc` and `.usd` files
and follow sublayers, references, payloads and variants; inherits, specializes, relocates and `.usdz` packages are
rejected, to be flattened with an OpenUSD tool first. Rendering
and geometry analysis are headless and use the CPU; neither Isaac Sim nor Python is required. The reader supports
WorldForge's mesh, evidence and material schema, including composed transforms.

- `inspect map.db` reads poses and camera calibration without decoding images; `--deep` measures the actual RGB-D
  availability.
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
  world frame; `--source-config` and `--depth-scale` describe its calibration/poses. Residual measures
  observation consistency, not ground-truth accuracy.
- `compare` checks a common frame via provenance, or `--same-frame` when the caller confirms it. It reports
  geometry statistics and sampled depth differences using the same cameras. `--views` reuses a manifest,
  `--tolerance` sets the difference threshold in metres, and `--output` writes both previews and
  delta images. The depth differences describe the visible surfaces in the sampled views, not a full 3-D
  distance field.

## Provenance and the fusion cache

Reconstruction embeds source content fingerprints, resolved calibration and poses, engine identity, parameters,
representative cameras and fusion statistics in USD metadata. Source file paths are absolute; the original recordings
are needed only for residual evaluation. One disposable `.wf-fusion-cache` in the output directory stores the
latest fused evidence. A different ceiling height reuses it, while changed input content,
calibration, voxel size or engine invalidates it. Use `--no-cache` to bypass it. The cache is not part of the USD.
Reconstruction uses every core. `--jobs N` limits it to N threads, which also lowers peak memory; the scene is the same.
