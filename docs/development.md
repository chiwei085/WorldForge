# Development

## Build

WorldForge is C++23 modules, built with [mcpp](https://github.com/mcpp-community/mcpp). The
third-party stack (OpenCV, RTAB-Map's database reader, Boost) is built from source by the same toolchain
through the index in `third_party/index`.

```sh
mcpp build --release
mcpp run --release wf -- --help
```

## Source layout

Modules import only from layers above them in this table.

| Directory | Holds |
|---|---|
| `src/core` | Geometry, images, meshes, files |
| `src/observe` | Views, RTAB-Map reading, calibration files, alignment of recordings |
| `src/fusion` | Sensor model, octree, evidence field, fusion cache |
| `src/scene` | The scene, and reading and writing it as USD |
| `src/build` | Evidence to scene: contour, reconstruction, simplification, texture, collision |
| `src/analysis` | Rasteriser, mesh statistics, previews and comparison, residual |
| `src/cli` | Arguments, JSON reports and provenance |

## Checks, and when each is needed

| Command | When | What it runs |
|---|---|---|
| `tests/check.sh` | Before every commit; needs clang-format 18 and `pip install usd-core` | Formatting, unit tests, CLI checks, and OpenUSD validation of the writers' output and of the reader on hand-built scenes. |
| `WF_TEST_DB=/path/to/rtabmap.db tests/check.sh` | After changing the pipeline, to run it on a real map | All of the above, then DB inspection, reconstruction, USD inspection, preview, residual, comparison and OpenUSD validation. |
| `<isaac-sim python> examples/isaac_sim.py scene.usda --image view.png` | After changing the colliders or the USD; needs Isaac Sim 5.1 and a GPU | PhysX must hold the collider's triangles, and a robot must drive over the floor until an obstacle stops it. Look at the picture too. |
| `benchmark/run.sh <wf>` | After changing fusion or meshing; needs the prefix of `third_party/refbuild`, downloads 2.3 GB once and takes about 10 minutes, or 25 with Isaac Sim | Compares where a robot fits and drives, and the surface, with the real room's, beside RTAB-Map's and Open3D's meshes. See [benchmark.md](benchmark.md). |

## CI and releases

Changes reach `main` through a pull request. Tests ask whether the code is right; CI asks whether the repository
still makes a program users can run. From a clean checkout it packs the program, runs `tests/check.sh`, then runs
the packed program on Ubuntu 22.04 and 24.04 with nothing of the build on them. Compiled dependencies are cached;
once a month CI builds without the cache.

To release, push a tag `v<version>` that matches `mcpp.toml` on a commit of `main` that CI has passed. The
release publishes the program that run built. A published version is never replaced: fix it in a new one.

## Maintaining the dependencies

- `third_party/refbuild/`: builds the third-party stack with CMake and mcpp's toolchain
  (`build.sh [pkg...]`), and generates the `third_party/index` recipes from that build
  (`gen_mcpp.py [pkg...]`).
- A dependency comes from mcpp's index if it is there, else from `third_party/index`. Its recipe is generated, never
  edited; a source fix is a patch in `third_party/refbuild/patches/`, listed under `patches` in `mcpp.toml` when the
  program needs it too.
- An installed package keeps the recipe it was installed with. After regenerating one, delete its directories in
  `.mcpp/.xlings/data/xpkgs/` and `~/.mcpp/cache/src/`.
