# WorldForge

Turns an RTAB-Map database into a simulation scene: a closed, textured OpenUSD stage with physics
colliders, in which every face says whether a sensor measured it or it was inferred.

## Convert a map

**Input:** an RTAB-Map database (`rtabmap.db`) recorded with an RGB-D camera rig.

**Command:** one step does the whole conversion.

```sh
./wf reconstruct map.db scene.usda
```

**Output:** `scene.usda` and `scene_albedo.png`, its texture. Keep the two files in the same
directory.

**Use:** open `scene.usda` in Isaac Sim, or in any other OpenUSD application. Coordinates are the
map's: metres, z up. The stage holds:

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

| Option | Default | Meaning |
|---|---|---|
| `--voxel` | 0.05 | Voxel size in metres: the resolution of the geometry. |
| `--depth-noise` | 0.002 | Depth std-dev at 1 m in metres, growing with depth squared, as for stereo and structured-light cameras (disparity noise / focal length / baseline). A property of the sensor: take it from the datasheet. |
| `ceiling_m` | nearest seen | Ceiling z in metres where none was seen: `./wf reconstruct map.db scene.usda 2.5`. |

Everything else is derived from these, as described in [docs/how-it-works.md](docs/how-it-works.md).

### Limits

- One horizontal floor: ramps and several storeys are not supported.
- RGB-D rigs only. Stereo rigs are rejected, and the noise model does not describe ToF or lidar.
- Static scenes: something that moves is kept or dropped by the majority of views.
- Structures thinner than the fusion band (1.7 voxels) thicken or merge.
- The scene is only as consistent as the map's poses and camera calibration. Views that disagree
  about where a surface is blur it or lose it.

## When a scene looks wrong

These commands are for investigating; none is needed to convert a map.

```sh
./wf ingest map.db                   # a summary of what the database holds: nodes, views, depth, poses
./wf evidence map.db [occupied.ply]  # the evidence field, optionally its solid voxels as a point cloud
./wf residual map.db                 # how well a reconstruction reproduces the depth it was built from
```

`residual` rebuilds the mesh from the database, with `--voxel` and `--depth-noise` as given; it does
not read an exported scene. It measures self-consistency, not accuracy against ground truth.

## More

| Purpose | Where |
|---|---|
| Convert a map | `wf reconstruct`, above |
| Investigate an input or a reconstruction | `wf ingest`, `wf evidence`, `wf residual`, above |
| How the scene is built | [docs/how-it-works.md](docs/how-it-works.md) |
| Change the code and check it | [docs/development.md](docs/development.md): `mcpp build`, `tools/check.sh` |
| Maintain the dependencies and publish releases | [docs/development.md](docs/development.md): packaging, smoke tests, reference build, CI |
