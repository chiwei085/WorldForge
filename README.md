# WorldForge

Turns spatial observations from one or more RTAB-Map databases into a simulation scene: a closed, textured OpenUSD stage with physics
colliders, in which every face says whether a sensor measured it or it was inferred.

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

## When a scene looks wrong

These commands are for investigating; none is needed to convert a map.

```sh
./wf ingest map.db                   # a summary of what the database holds: nodes, views, depth, poses
./wf evidence map.db [occupied.ply]  # the evidence field, optionally its solid voxels as a point cloud
./wf residual map.db                 # how well a reconstruction reproduces the depth it was built from
```

All four commands accept the same recording and calibration options. `residual` rebuilds the mesh from
the observations with the same reconstruction options, including the ceiling and smoothing. It reports
coverage, residuals against the requested finest voxel and the local adaptive resolution.
`--every N` samples every Nth node of each recording, including all its cameras. Residuals measure self-consistency with
the calibrated observations and cannot establish accuracy against ground truth.

## More

| Purpose | Where |
|---|---|
| Convert a map | `wf reconstruct`, above |
| Investigate an input or a reconstruction | `wf ingest`, `wf evidence`, `wf residual`, above |
| How the scene is built | [docs/how-it-works.md](docs/how-it-works.md) |
| Change the code and check it | [docs/development.md](docs/development.md): `mcpp build`, `tools/check.sh` |
| Maintain the dependencies and publish releases | [docs/development.md](docs/development.md): packaging, smoke tests, reference build, CI |
