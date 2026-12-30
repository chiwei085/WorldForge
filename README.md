# WorldForge

WorldForge reconstructs indoor simulation scenes from RGB-D recordings stored in RTAB-Map databases. It exports an
OpenUSD stage for Isaac Sim containing a closed, textured visual mesh and collision geometry based on the measured
surfaces. Labels on the visual mesh distinguish observed surfaces from geometry inferred to complete the room.
Reconstruction and scene inspection run entirely on the CPU.

![Reconstructed living room with texture, evidence labels and collision geometry](docs/images/living-room.jpg)

*Reconstruction from 30 noisy depth frames showing the textured mesh, evidence labels (green for observed surfaces,
orange for inferred surfaces) and collider from left to right. Data from the
[ICL-NUIM](https://www.doc.ic.ac.uk/~ahanda/VaFRIC/iclnuim.html) living room, Handa et al. 2014,
[CC BY 3.0](https://creativecommons.org/licenses/by/3.0/).*

## How accurate it is

Measured against the true surface of the ICL-NUIM living room, from 30 frames with simulated sensor noise and true camera
poses. Every tool gets the same recording. The F-score balances how much of the mesh is right with how much of the visible
room it covers, within 5 cm and within 2 cm.

| Mesh | F-score, 5 cm | F-score, 2 cm | Mean error | Triangles |
|---|---|---|---|---|
| **`wf` collider, 5 cm voxels (default)** | **98.2%** | 75.6% | 1.5 cm | **45 k** |
| Open3D TSDF, 5 cm voxels | 97.2% | 76.4% | 1.4 cm | 79 k |
| **`wf` collider, 2 cm voxels** | 98.5% | **88.2%** | **1.1 cm** | 335 k |
| Open3D TSDF, 2 cm voxels | **98.8%** | 82.5% | 1.3 cm | 651 k |
| `rtabmap-export --mesh` | 95.8% | 80.4% | 2.1 cm | 285 k |
| `wf` visual mesh, 5 cm voxels | 91.6% | 65.4% | 4.4 cm | 72 k |

- At the same voxel size the collider is about as accurate as Open3D's fusion with 43 to 49% fewer triangles, and at 2 cm
  voxels it puts the most surface within 2 cm of the truth.
- The visual mesh scores lower because it is closed: it also covers what no camera saw. Its `inferred` label marks those
  faces.
- Without noise, Open3D with 2 cm voxels is the most accurate. This is one synthetic room with perfect poses; real maps
  add drift and calibration error. [All results, the method and how to repeat it](docs/benchmark.md).

On four real recordings of 175 to 259 MB, a scene takes one to one and a half minutes on a 28-thread desktop. In Isaac Sim
5.1 a Nova Carter drove on all four colliders until an obstacle stopped it.

## Quick start

Releases include a standalone x86-64 Linux executable with its own C runtime, tested on Ubuntu 22.04 and 24.04.
Run `wf` on the simulation workstation.

```sh
curl -fLo wf https://github.com/chiwei085/WorldForge/releases/latest/download/wf-<version>-linux-x86_64
chmod +x wf
./wf reconstruct map.db scene.usda
# Several recordings of the same place, each in its own map frame
./wf reconstruct map.db scene.usda --add second.db --add third.db
```

Reconstruction writes `scene.usda` and its texture `scene_albedo.png`, which should be kept in the same directory.
Scene coordinates use metres with Z up, in the coordinate frame of the first map. Build instructions are in
[docs/development.md](docs/development.md).

## Scene structure

| Prim | Description |
|---|---|
| `/World/Scene` | Textured visual mesh with faces partitioned into the `observed` and `inferred` GeomSubsets of family `evidence`. |
| `/World/Collision` | An invisible static triangle-mesh collider (UsdPhysics) for the measured surfaces. |
| `/World/Ground` | An invisible floor-plane collider that also covers unobserved floor regions. |

Lighting is configured in the simulator. Since the visual mesh encloses the room, lights must be placed inside it.
The [Isaac Sim example](examples/isaac_sim.py) demonstrates loading and lighting a scene in Isaac Sim 5.1 and
validating its collider with a Nova Carter driving test.

```sh
<isaac-sim python> examples/isaac_sim.py scene.usda --image view.png
```

## Scene inspection and refinement

Each scene stores its source information, calibration and reconstruction parameters. `wf` uses this information to
inspect the exported geometry, evaluate its consistency with the original measurements and compare reconstructions.

```sh
./wf preview scene.usda preview/                          # texture, geometry, depth, evidence, normals, collider
./wf residual scene.usda                                  # depth residuals against the source observations
./wf reconstruct map.db finer.usda --voxel 0.02           # reconstruct at a finer resolution
./wf compare scene.usda finer.usda --output comparison/   # compare from the same viewpoints
```

Use `--voxel` to set the finest reconstruction resolution and `--depth-noise` to specify the camera's depth standard
deviation at one metre. See the [command reference](docs/commands.md) for calibration and other reconstruction settings.

## Limits

- Floor reconstruction assumes a single horizontal floor, so ramps and multiple storeys are unsupported.
- Floor flattening in the collider can absorb low obstacles such as cables and door sills within √3 voxel widths
  of the floor (8.7 cm at the default 5 cm resolution and 5.2 cm at 3 cm). Larger discrepancies in reconstructed floor
  heights remain, so finer voxel sizes require more accurate poses and calibration. The visual mesh retains low objects.
- Input is limited to RGB-D rigs. Stereo rigs are unsupported, and the depth noise model does not cover ToF or lidar.
- Automatic registration requires gravity-aligned recordings with sufficient image overlap and does not correct drift
  within individual recordings.
- Reconstruction assumes a static environment. Moving objects can leave inconsistent surface evidence.
- Structures below their local measurement and voxel resolution may thicken or merge.
- Topology reconstruction and initial contour extraction operate on the finest lattice. Despite compact free-space
  storage, computational costs can grow substantially at fine resolutions in large scenes.
- Reconstruction accuracy depends on the map's camera poses and calibration. Inconsistent observations can blur
  surfaces or prevent their reconstruction.

## Documentation

| Topic | Reference |
|---|---|
| Commands and options | [docs/commands.md](docs/commands.md) |
| Reconstruction methods and references | [docs/how-it-works.md](docs/how-it-works.md) |
| Accuracy benchmark | [docs/benchmark.md](docs/benchmark.md) |
| Development, validation and releases | [docs/development.md](docs/development.md) |
