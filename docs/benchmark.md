# Accuracy benchmark

`benchmark/run.sh` scores `wf` and two established tools against the true surface of a synthetic room.

```sh
third_party/refbuild/build.sh          # once; builds RTAB-Map
pip install open3d usd-core
mcpp build --release
benchmark/run.sh <path to wf> [output directory]
```

It downloads 1 GB from the dataset's site once, into `~/.cache/worldforge/benchmark`. It is a tool for developers, not a CI
check.

## Method

- **Data:** the living room of [ICL-NUIM](https://www.doc.ic.ac.uk/~ahanda/VaFRIC/iclnuim.html) (Handa et al., ICRA 2014,
  CC BY 3.0), trajectory 2, with and without its simulated sensor noise. RTAB-Map's default rate of one frame per second
  gives 30 frames; it leaves one out of the map, so `wf` and `rtabmap-export` use 29 and Open3D 30.
- **Poses:** the true ones, moved once into the room model's frame by aligning the noise-free depth to it. That depth then
  lies 0.35 mm from the model (median), so errors in the tables come from the reconstruction. No mesh is aligned
  afterwards.
- **Score:** one random point per square centimetre and distances between surfaces. Accuracy is from the mesh to the truth,
  completion from the truth to the mesh; precision and recall are the shares within 5 or 2 cm, and F is their harmonic mean.
  As in GO-Surf (arXiv 2206.14735), surface no camera could see does not count; visibility is tested on each mesh itself.
  "With unseen faces" counts the whole mesh instead.
- **Other tools:** RTAB-Map's own `rtabmap-export --mesh` with its defaults (Poisson), and Open3D's `VoxelBlockGrid` with a
  truncation of 4 voxels, keeping surface that a single frame saw.
- `wf` runs with its defaults apart from `--voxel`.
- A repeat gives `wf` and `rtabmap-export` the same scores; Open3D's vary by less than 0.1 points, as its triangles come in
  another order.

## Results

With sensor noise:

| Mesh | Accuracy, mean / median (cm) | Completion (cm) | Precision / recall / F, 5 cm (%) | Precision / recall / F, 2 cm (%) | Precision with unseen faces, 5 cm (%) | Triangles |
|---|---|---|---|---|---|---|
| `wf` collider, 5 cm | 1.46 / 1.13 | 1.83 | 99.3 / 97.0 / 98.2 | 76.3 / 74.9 / 75.6 | 99.0 | 44,583 |
| Open3D TSDF, 5 cm | 1.42 / 1.27 | 1.96 | 98.7 / 95.7 / 97.2 | 79.5 / 73.5 / 76.4 | 97.4 | 78,507 |
| `wf` collider, 2 cm | 1.07 / 0.93 | 1.45 | 99.9 / 97.1 / 98.5 | 88.6 / 87.8 / 88.2 | 99.9 | 334,994 |
| Open3D TSDF, 2 cm | 1.32 / 1.22 | 1.45 | 99.8 / 97.8 / 98.8 | 81.8 / 83.3 / 82.5 | 99.7 | 650,838 |
| `rtabmap-export --mesh` | 2.13 / 1.03 | 2.22 | 97.7 / 94.0 / 95.8 | 84.0 / 77.1 / 80.4 | 96.8 | 285,074 |
| `wf` visual, 5 cm | 4.36 / 1.46 | 2.28 | 91.3 / 92.0 / 91.6 | 64.2 / 66.6 / 65.4 | 67.5 | 71,588 |
| `wf` visual, `observed` faces, 5 cm | 1.65 / 1.28 | 2.61 | 98.4 / 90.7 / 94.4 | 71.6 / 65.2 / 68.3 | 98.0 | 45,356 |
| `wf` visual, 2 cm | 5.45 / 1.12 | 1.84 | 84.7 / 91.8 / 88.1 | 74.1 / 81.1 / 77.5 | 55.4 | 552,478 |
| `wf` visual, `observed` faces, 2 cm | 1.16 / 0.94 | 2.68 | 99.7 / 90.1 / 94.7 | 89.3 / 78.6 / 83.7 | 99.6 | 306,482 |

Without noise:

| Mesh | Accuracy, mean / median (cm) | Completion (cm) | Precision / recall / F, 5 cm (%) | Precision / recall / F, 2 cm (%) | Precision with unseen faces, 5 cm (%) | Triangles |
|---|---|---|---|---|---|---|
| `wf` collider, 5 cm | 0.47 / 0.22 | 0.76 | 99.7 / 98.8 / 99.2 | 96.3 / 94.2 / 95.2 | 99.1 | 30,294 |
| Open3D TSDF, 5 cm | 0.55 / 0.28 | 0.95 | 98.4 / 97.3 / 97.8 | 95.7 / 92.0 / 93.8 | 96.7 | 77,854 |
| `wf` collider, 2 cm | 0.66 / 0.07 | 0.47 | 98.5 / 97.9 / 98.2 | 98.4 / 96.4 / 97.4 | 97.4 | 167,801 |
| Open3D TSDF, 2 cm | 0.29 / 0.24 | 0.46 | 99.9 / 99.0 / 99.4 | 99.0 / 98.0 / 98.5 | 99.7 | 481,223 |
| `rtabmap-export --mesh` | 0.26 / 0.13 | 1.06 | 100.0 / 96.5 / 98.2 | 98.9 / 93.6 / 96.1 | 100.0 | 271,409 |
| `wf` visual, 5 cm | 2.94 / 0.22 | 1.08 | 93.7 / 95.5 / 94.6 | 86.6 / 87.7 / 87.2 | 72.3 | 52,294 |
| `wf` visual, `observed` faces, 5 cm | 0.52 / 0.18 | 1.47 | 99.4 / 94.4 / 96.8 | 94.2 / 86.4 / 90.1 | 98.8 | 30,790 |
| `wf` visual, 2 cm | 4.27 / 0.09 | 1.01 | 86.5 / 93.0 / 89.7 | 84.5 / 89.7 / 87.0 | 59.9 | 346,554 |
| `wf` visual, `observed` faces, 2 cm | 0.75 / 0.07 | 1.86 | 98.3 / 91.5 / 94.7 | 98.1 / 87.7 / 92.6 | 97.0 | 159,016 |

## Reading them

- The default collider has the best 5 cm F-score of the 5 cm meshes, with and without noise. At 2 cm voxels it is the most
  accurate under noise and has the best 2 cm F-score, while Open3D is 0.3 points ahead at 5 cm.
- Without noise, Open3D at 2 cm voxels is the best overall.
- The visual mesh is closed, so visible gaps such as those under furniture get a surface that is not in the room. Its
  `observed` faces are accurate but cover less than the collider.

## What it does not show

- Drift, wrong camera calibration and real sensor artefacts: the poses are perfect and the noise is a model.
- Other rooms. This one sequence also exposed a defect that was then fixed (noisy readings of a wall built a second surface
  in front of it, which cost the default collider 7 points of F-score at 5 cm), so it is not an independent test of that
  fix. No parameter was tuned on it.
- Texture quality, and speed.
