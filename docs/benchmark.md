# Simulation benchmark

`benchmark/run.sh` asks whether a robot meets the same world in a scene as in the real room. It compares scenes from `wf`
and meshes from two established tools with the true geometry of a synthetic room.

```sh
third_party/refbuild/build.sh          # once; builds RTAB-Map
pip install open3d usd-core
mcpp build --release
ISAAC_PYTHON=<isaac-sim python> benchmark/run.sh <path to wf> [output directory]
```

Without `ISAAC_PYTHON` it skips the drives. It downloads 2.3 GB from the dataset's site once, into
`~/.cache/worldforge/benchmark`. It is a tool for developers, not a CI check.

## Recordings

The living room of [ICL-NUIM](https://www.doc.ic.ac.uk/~ahanda/VaFRIC/iclnuim.html) (Handa et al., ICRA 2014, CC BY 3.0),
trajectories 2 and 3, at RTAB-Map's default of one frame per second (29 and 41 frames), in three conditions:

- without noise and with the true poses;
- with the dataset's simulated sensor noise and the true poses;
- with the noise and the poses of RTAB-Map's own odometry and mapping, which drift by 7.7 cm RMS (16 cm at most) in
  trajectory 2 and by 2.9 cm (7.4 cm) in trajectory 3. Every tool gets the same poses.

The poses are moved into the room model's frame once, by aligning the noise-free depth to it; that depth then lies 0.3 mm
from the model (median). No mesh is aligned afterwards, so drift counts as error.

## Measures

No published benchmark of this kind was found, so its parts come from published robot settings. The robot is NVIDIA's Nova
Carter with the outline and the 5 cm map cell of its Nav2 settings. An obstacle is any surface 10 to 62 cm above the floor,
as in the occupancy map of Isaac Sim's navigation tutorial. Poses lie on a 2 cm grid with 16 headings.

- **False obstacles:** share of the poses the robot can reach in the room at which the scene blocks it. In brackets, only
  poses with 5 cm to spare on all sides: errors a navigation map could tell apart.
- **Missed obstacles:** share of the poses blocked by surface some camera saw at which the scene lets the robot through. In
  brackets, only poses at least 5 cm deep in the obstacle.
- **Reachable agreement:** intersection over union of the poses reachable in the room and in the scene, without poses that
  only unseen surface blocks.
- **Drives alike:** the robot drives 40 straight courses at 0.5 m/s in Isaac Sim 5.1, chosen in the real room and ending at
  an obstacle some camera saw. Share that end within 5 cm of where the same drive ends on the true geometry, as Kadian et al.
  (arXiv 1912.06321) pair real and simulated runs. With 40 drives, differences under about 15 points mean little.
- **Physics step:** median time of a 60 Hz step during these drives, on an RTX 4090 and a Core i7-14700K.
- **F-score:** harmonic mean of the shares of the mesh near the truth and of the truth near the mesh, within 5 and 2 cm. As
  in GO-Surf (arXiv 2206.14735), surface no camera could see does not count.

`wf` runs with its defaults apart from `--voxel`, and is judged with its own `/World/Ground`. `rtabmap-export --mesh` runs
with its defaults, Open3D's `VoxelBlockGrid` with a truncation of 4 voxels, keeping surface that a single frame saw. Its
loose pieces under 50 triangles are removed, as Wanderland (arXiv 2511.20620) does; "not tidied" keeps them. Neither tool
makes a floor where none was seen, so both get a perfect floor plane.

## Results

### Trajectory 2

| Recording | Mesh | False obstacles (%) | Missed obstacles (%) | Reachable agreement | Drives alike (%) | Physics step (ms) | F-score, 5 / 2 cm (%) | Triangles |
|---|---|---|---|---|---|---|---|---|
| no noise, true poses | `wf`, 5 cm (default) | 10.7 (0.7) | 0.9 (0.3) | 0.87 | 72 | 1.6 | 99.2 / 95.3 | 30,266 |
| no noise, true poses | Open3D, 5 cm | 15.7 (8.6) | 1.1 (0.1) | 0.81 | 57 | 1.8 | 97.7 / 93.8 | 77,354 |
| no noise, true poses | `wf`, 2 cm | 14.2 (6.4) | 0.2 (0.0) | 0.85 | – | – | 98.2 / 97.4 | 166,773 |
| no noise, true poses | Open3D, 2 cm | 8.3 (1.2) | 0.8 (0.3) | 0.90 | – | – | 99.4 / 98.4 | 479,802 |
| no noise, true poses | Open3D, 2 cm, not tidied | 8.3 (1.2) | 0.7 (0.1) | 0.90 | – | – | 99.4 / 98.5 | 481,207 |
| no noise, true poses | `rtabmap-export` | 5.7 (0.1) | 1.0 (0.6) | 0.93 | 72 | 2.7 | 98.2 / 96.1 | 271,409 |
| sensor noise, true poses | `wf`, 5 cm (default) | 16.5 (0.8) | 1.0 (0.4) | 0.81 | 70 | 1.9 | 98.1 / 75.1 | 43,748 |
| sensor noise, true poses | Open3D, 5 cm | 20.0 (8.1) | 1.9 (1.0) | 0.77 | 65 | 2.1 | 96.8 / 76.0 | 77,119 |
| sensor noise, true poses | `wf`, 2 cm | 9.4 (0.0) | 1.4 (0.9) | 0.88 | – | – | 98.5 / 88.0 | 333,231 |
| sensor noise, true poses | Open3D, 2 cm | 11.6 (0.4) | 1.7 (1.0) | 0.86 | – | – | 98.4 / 82.1 | 643,062 |
| sensor noise, true poses | Open3D, 2 cm, not tidied | 77.4 (75.2) | 0.5 (0.1) | 0.12 | – | – | 98.8 / 82.4 | 653,409 |
| sensor noise, true poses | `rtabmap-export` | 22.9 (11.5) | 0.4 (0.1) | 0.77 | 52 | 3.1 | 95.8 / 80.4 | 285,074 |
| sensor noise, RTAB-Map's poses | `wf`, 5 cm (default) | 19.2 (3.1) | 2.2 (0.9) | 0.76 | 45 | 2.0 | 86.2 / 56.0 | 49,804 |
| sensor noise, RTAB-Map's poses | Open3D, 5 cm | 22.3 (10.7) | 2.9 (1.4) | 0.70 | 45 | 2.1 | 85.5 / 51.3 | 88,792 |
| sensor noise, RTAB-Map's poses | `wf`, 2 cm | 12.9 (1.0) | 2.2 (0.9) | 0.81 | – | – | 86.1 / 61.2 | 391,229 |
| sensor noise, RTAB-Map's poses | Open3D, 2 cm | 12.4 (2.1) | 2.7 (1.1) | 0.80 | – | – | 87.1 / 55.8 | 652,216 |
| sensor noise, RTAB-Map's poses | Open3D, 2 cm, not tidied | 70.0 (65.1) | 1.1 (0.4) | 0.18 | – | – | 87.7 / 56.3 | 665,160 |
| sensor noise, RTAB-Map's poses | `rtabmap-export` | 23.5 (10.3) | 1.3 (0.5) | 0.75 | 45 | 2.6 | 81.3 / 56.9 | 292,813 |

### Trajectory 3

| Recording | Mesh | False obstacles (%) | Missed obstacles (%) | Reachable agreement | Drives alike (%) | Physics step (ms) | F-score, 5 / 2 cm (%) | Triangles |
|---|---|---|---|---|---|---|---|---|
| no noise, true poses | `wf`, 5 cm (default) | 2.0 (0.0) | 6.2 (4.6) | 0.87 | 88 | 1.8 | 99.3 / 94.9 | 22,410 |
| no noise, true poses | Open3D, 5 cm | 2.7 (1.4) | 8.7 (5.8) | 0.83 | 78 | 1.7 | 98.6 / 95.2 | 54,147 |
| no noise, true poses | `wf`, 2 cm | 2.0 (0.7) | 2.8 (1.4) | 0.93 | – | – | 99.2 / 98.8 | 123,695 |
| no noise, true poses | Open3D, 2 cm | 1.0 (0.1) | 2.7 (0.8) | 0.94 | – | – | 99.7 / 98.8 | 335,654 |
| no noise, true poses | Open3D, 2 cm, not tidied | 0.9 (0.1) | 1.7 (0.0) | 0.98 | – | – | 99.8 / 98.8 | 336,532 |
| no noise, true poses | `rtabmap-export` | 2.2 (0.0) | 1.3 (0.2) | 0.97 | 98 | 1.9 | 99.7 / 98.8 | 200,954 |
| sensor noise, true poses | `wf`, 5 cm (default) | 5.6 (0.2) | 6.6 (4.8) | 0.84 | 85 | 1.4 | 98.7 / 83.8 | 33,749 |
| sensor noise, true poses | Open3D, 5 cm | 4.4 (1.2) | 8.0 (5.2) | 0.82 | 78 | 1.5 | 98.3 / 89.9 | 60,768 |
| sensor noise, true poses | `wf`, 2 cm | 3.2 (0.0) | 2.8 (1.4) | 0.92 | – | – | 99.2 / 95.8 | 247,294 |
| sensor noise, true poses | Open3D, 2 cm | 2.8 (0.1) | 6.5 (4.7) | 0.86 | – | – | 98.8 / 94.2 | 438,490 |
| sensor noise, true poses | Open3D, 2 cm, not tidied | 20.3 (17.0) | 0.8 (0.0) | 0.80 | – | – | 99.1 / 94.5 | 445,030 |
| sensor noise, true poses | `rtabmap-export` | 4.7 (0.7) | 7.1 (5.5) | 0.87 | 95 | 1.5 | 98.6 / 93.8 | 212,261 |
| sensor noise, RTAB-Map's poses | `wf`, 5 cm (default) | 5.7 (0.3) | 7.1 (4.9) | 0.83 | 80 | 1.8 | 95.9 / 68.6 | 36,548 |
| sensor noise, RTAB-Map's poses | Open3D, 5 cm | 5.2 (1.3) | 9.0 (6.2) | 0.80 | 78 | 1.7 | 97.4 / 80.3 | 57,905 |
| sensor noise, RTAB-Map's poses | `wf`, 2 cm | 4.0 (0.0) | 3.5 (1.5) | 0.92 | – | – | 99.1 / 81.9 | 261,029 |
| sensor noise, RTAB-Map's poses | Open3D, 2 cm | 2.8 (0.0) | 9.8 (7.3) | 0.86 | – | – | 98.4 / 84.3 | 431,704 |
| sensor noise, RTAB-Map's poses | Open3D, 2 cm, not tidied | 22.7 (20.5) | 1.1 (0.1) | 0.77 | – | – | 98.9 / 84.4 | 438,334 |
| sensor noise, RTAB-Map's poses | `rtabmap-export` | 4.6 (0.3) | 5.1 (3.2) | 0.93 | 98 | 1.8 | 98.0 / 80.9 | 217,923 |

### Floor and evidence labels of `wf`

- The floor under the robot is 0.1 to 1.1 cm off (median) and at most 2.2 cm for 95% of it, without holes, in all six
  recordings and at both voxel sizes.
- Of the area labelled `observed`, 97 to 99.6% lies within 5 cm of real surface with true poses. With RTAB-Map's poses it is
  94 to 99% in trajectory 3 and 83 to 85% in trajectory 2, where the poses are off by more than that.
- Of the area labelled `inferred`, 83 to 91% is indeed more than 5 cm from any surface a camera saw. The rest is real,
  visible surface that `wf` failed to recognise as measured.

## Reading them

- With noise, `wf` at 2 cm voxels agrees best with the room or within 0.01 of the best. At its default 5 cm it is ahead of
  Open3D at 5 cm in every recording, but behind `rtabmap-export` in trajectory 3 and without noise.
- Surface accuracy hides what matters to a robot. Untidied, Open3D at 2 cm has the best 5 cm F-score of trajectory 2 with
  noise and blocks 77% of the free poses, with specks that hold almost no area.
- On surface accuracy `wf` and Open3D are on a par. With RTAB-Map's poses in trajectory 3 the default collider is clearly
  less accurate than Open3D's (68.6 against 80.3% within 2 cm).
- Fewer triangles are not an advantage of `wf` in themselves: Open3D's meshes simplified to the same number score the same
  within 0.1 points of F-score and 0.2 points of false obstacles. Nor do they show in the physics step, which varies as much
  between runs as between meshes in trajectory 3; only `rtabmap-export` in trajectory 2 is slower throughout.
- Without noise, others do better: `rtabmap-export` in both trajectories, and Open3D at 2 cm.
- The visual mesh scores lower than the collider even on visible surface (92 against 98% F-score at 5 cm in trajectory 2
  with noise). That is real error where it closes gaps that cameras could see into, not a penalty for unseen areas.
- Small things get lost with noise at 5 cm voxels: all of the plant and the sofa's feet in trajectory 3, and a third of a lamp
  post in trajectory 2. At 2 cm less is lost.

## What it does not show

- Other rooms, and real cameras: the noise is a model, and calibration is perfect.
- An independent test of every fix. Trajectory 2 exposed walls doubled by noise and loose specks that stopped the robot;
  trajectory 3 confirmed those fixes, then exposed a table top taken for the floor, which was fixed too. No parameter was
  fitted to their scores, but the floor rule (the lowest peak with half the area of the highest) was chosen after seeing
  the height profiles of these and four real recordings.
- Texture quality, manipulation, and robots that differ much from the Nova Carter.
