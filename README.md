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

## Does a robot meet the same world?

A scene is useful for simulation if a robot is stopped where the real room would stop it, and nowhere else. The
[benchmark](docs/benchmark.md) checks that against a room whose true geometry is known, for every position and heading of
a Nova Carter.

![Floor plans of two recordings comparing where the robot fits](docs/images/where-a-robot-fits.png)

*Default scenes from two recordings of the ICL-NUIM living room, with sensor noise and RTAB-Map's own drifting poses.
Green: the robot can get there in the room and in the scene. Orange: only in the room. Blue: only in the scene. Black: the
collider; grey: real obstacles that it lacks.*

All methods use the same noisy depth frames and RTAB-Map camera poses within each trajectory. Open3D TSDF meshes have
loose pieces removed. Open3D and `rtabmap-export --mesh` are evaluated with a perfect floor plane, while `wf` uses its own
reconstructed floor.

- **False obstacles ↓** — percentage of poses free in the real room that the scene blocks.
- **Missed obstacles ↓** — percentage of poses blocked by observed real surfaces that the scene leaves free.
- **Reachable agreement ↑** — intersection over union (IoU) of the reachable pose sets, excluding poses blocked only by
  unseen surfaces. 1.00 is perfect agreement.

### Trajectory 2 (7.7 cm RMS pose drift)

| Method | False obstacles ↓ | Missed obstacles ↓ | Reachable agreement ↑ |
|---|---:|---:|---:|
| `wf` — 5 cm (default) | 19.2% | 2.2% | 0.76 |
| Open3D TSDF — 5 cm | 22.3% | 2.9% | 0.70 |
| `wf` — 2 cm | 12.9% | 2.2% | 0.81 |
| Open3D TSDF — 2 cm | 12.4% | 2.7% | 0.80 |
| `rtabmap-export --mesh` | 23.5% | 1.3% | 0.75 |

### Trajectory 3 (2.9 cm RMS pose drift)

| Method | False obstacles ↓ | Missed obstacles ↓ | Reachable agreement ↑ |
|---|---:|---:|---:|
| `wf` — 5 cm (default) | 5.7% | 7.1% | 0.83 |
| Open3D TSDF — 5 cm | 5.2% | 9.0% | 0.80 |
| `wf` — 2 cm | 4.0% | 3.5% | 0.92 |
| Open3D TSDF — 2 cm | 2.8% | 9.8% | 0.86 |
| `rtabmap-export --mesh` | 4.6% | 5.1% | 0.93 |

*5 cm and 2 cm refer to voxel sizes. The two obstacle error rates have different denominators.*

- **Obstacles are where they should be.** With the default settings about 3% at most of the free poses more than 5 cm from
  anything real are blocked; most errors are obstacles a few centimetres too thick.
- **The floor is there and flat.** It lies about 1 cm or less from the real one (median), without holes. The other two tools mesh
  only the floor that was seen; the benchmark gives them a perfect one.
- **You can tell what was measured.** 94 to 99% of the area labelled `observed` lies within 5 cm of a real surface, or 83%
  in the recording with the larger drift (8 cm). `inferred` marks what to distrust.
- **Pose drift affects driving accuracy.** In Isaac Sim, 45% of 40 drives ended within 5 cm of their endpoint in the true
  room geometry on trajectory 2 for all three tools (at 5 cm for `wf` and Open3D). On trajectory 3, the rates were 80% for
  `wf`, 78% for Open3D and 98% for `rtabmap-export`. Thin parts such as plant leaves and lamp posts are partly lost at 5 cm
  voxels.

This is one synthetic room. On surface accuracy alone `wf` is on a par with Open3D's fusion, not ahead of it; the
[full results](docs/benchmark.md) include the cases where others do better.

On four real recordings of 175 to 259 MB, a scene takes one to one and a half minutes on a 28-thread desktop.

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
| Simulation benchmark | [docs/benchmark.md](docs/benchmark.md) |
| Development, validation and releases | [docs/development.md](docs/development.md) |
| Changes between versions | [CHANGELOG.md](CHANGELOG.md) |
