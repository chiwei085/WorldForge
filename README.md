# WorldForge

Observation-aware SLAM-to-Simulation compiler: turns an RTAB-Map database into a closed, textured
scene (OpenUSD or OBJ) in which every face says whether a sensor measured it or it was inferred.

## Install

Releases carry prebuilt programs for x86-64 and AArch64 Linux that bring their own C runtime, so the
same file runs on any distribution of that architecture (CI runs them on CentOS 7, Rocky 8, Debian 11, Ubuntu 20.04, 22.04 and 24.04, Fedora,
openSUSE Leap, Arch and Alpine):

```sh
# one executable; it unpacks itself into ~/.cache/mcpp on first run
curl -fLo wf https://github.com/chiwei085/WorldForge/releases/latest/download/wf-<version>-linux-x86_64
chmod +x wf && ./wf --help

# or a directory with a ./wf launcher, unpacked wherever you like
tar -xzf wf-<version>-linux-x86_64.tar.gz && wf-<version>-linux-x86_64/wf --help
```

`wf-<version>-linux-<arch>.sha256` beside them lists their checksums; for AArch64 take the
`aarch64` files.

## Build

WorldForge is C++23 modules, built with [mcpp](https://github.com/mcpp-community/mcpp). The
third-party stack (OpenCV, PCL, RTAB-Map core, Boost) is built from source by the same toolchain
through the index in `third_party/index`.

```sh
mcpp build --release
mcpp run --release wf -- --help
```

## Use

```sh
wf ingest map.db                      # what the database holds
wf evidence map.db [occupied.ply]     # the evidence field, optionally its solid voxels
wf reconstruct map.db scene.usda      # textured scene: .usda or .obj, plus scene_albedo.png
wf residual map.db                    # how well the scene reproduces the depth it was built from
```

Coordinates are the map's: metres, z up. In USD the faces are partitioned into the `observed` and
`inferred` GeomSubsets of family `evidence`, and in OBJ into groups of the same names.

### Inputs that are yours to set

| Option | Default | Meaning |
|---|---|---|
| `--voxel` | 0.05 | Voxel size in metres: the resolution of the geometry. |
| `--depth-noise` | 0.002 | Depth std-dev at 1 m in metres, growing with depth squared, as for stereo and structured-light cameras (disparity noise / focal length / baseline). A property of the sensor: take it from the datasheet. |
| `ceiling_m` (reconstruct) | nearest seen | Ceiling height where none was seen. |

Everything else is derived from these two: the reading weight is the probability that its error stays
within a voxel, surfaces are placed out to the depth where the noise outgrows the fusion band (the
voxel diagonal), and rays are sampled at two per voxel.

## How it works

1. **Evidence** (`src/evidence.cppm`): every view measures every voxel centre it sees once, as the
   signed distance to the surface along the ray nearest the centre. A voxel is free or solid by the
   side most views saw its centre on (the sign of the median, robust to reflections that overshoot),
   and unknown until a correct reading is more likely than not.
2. **Reconstruction** (`src/reconstruction.cppm`): the free space reachable from the cameras, above
   the floor the robot stands on, closed into a watertight quad mesh. Faces against measured surface
   are `observed` and placed by the signed distances. The rest are `inferred`. Columns that never saw
   their ceiling take the nearest ceiling that was seen.
3. **Texture** (`src/texture.cppm`): each observed face is painted from the views that see it,
   exposure-equalised. Inferred faces take the nearest colour.

## Limits

- One horizontal floor: ramps and several storeys are not supported.
- RGB-D rigs only. Stereo rigs are rejected, and the noise model does not describe ToF or lidar.
- Static scenes: something that moves is kept or dropped by the majority of views.
- Structures thinner than the fusion band (1.7 voxels) thicken or merge.
- `wf residual` measures self-consistency, not accuracy against ground truth.

## Checks

```sh
tools/check.sh                                # formatting, unit tests, CLI
WF_TEST_DB=/path/to/rtabmap.db tools/check.sh # also the pipeline on a real map
tools/package.sh && tools/smoke.sh            # the release artifacts, run in other distributions (docker)
```

CI runs all three on every push, for x86-64 and AArch64, inside an image that already holds the
compiled third-party stack (`tools/ci/Dockerfile`; rebuilt only when the dependencies change).
Pushing a tag `v<version>` that matches `mcpp.toml` publishes the tested artifacts as a GitHub release.
