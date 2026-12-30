# Changelog

## 0.2.0

Scenes are meant to be developed: rebuilt, inspected and compared, and trusted by a robot in simulation.

### Changed for users of 0.1.0

- `wf ingest` is now `wf inspect`, which also reads saved scenes.
- `wf residual` takes a saved scene instead of a database, and measures the geometry that was exported.
- `wf evidence` and OBJ output are gone; scenes are written as OpenUSD only.
- Prebuilt programs are for x86-64 only, as a single executable. AArch64 and the `.tar.gz` are no longer built.

### Added

- Several recordings in one scene with `--add`, registered automatically or taken as they are with `--aligned`.
- `wf preview` renders a scene's texture, geometry, depth, evidence labels, normals and collider without a GPU.
- `wf compare` shows how two scenes differ from the same viewpoints.
- Scenes carry their sources, calibration, camera poses and parameters, so they can be checked later.
- Depth calibration per source and camera with `--depth-scale`, `--max-depth` and `--source-config`.
- Fused observations are cached; `--no-cache` skips that, and `--jobs` limits the threads.
- `examples/isaac_sim.py` loads a scene in Isaac Sim 5.1 and drives a robot on its collider.
- `benchmark/run.sh` compares where a robot fits and how it drives with a room whose true geometry is known.

### Improved

- The voxel resolution adapts to what the observations support, and thin objects seen from several places are kept.
- Meshes and colliders are simplified within the measurement's precision.
- Fusion runs on all cores; the result does not depend on how many.

### Fixed

- The collider has one flat floor. Misaligned views used to leave steps that stop wheels.
- A table or sofa is no longer taken for the floor when more of it was seen.
- Small loose pieces no longer stop a robot in mid-floor. Small parts seen without what holds them are lost with them.
- A wall's noise no longer builds a second surface in front of it.

### Known limits

- At the default 5 cm voxels, thin parts such as lamp posts and leaves can be lost under noise.
- Drift within a recording is not corrected.
- Scenes edited to use `inherits`, `specializes`, `relocates` or `.usdz` cannot be read back; flatten them first.

## 0.1.0

First version: turns an RTAB-Map database into a closed, textured OpenUSD scene with colliders, in which every face says
whether it was observed or inferred.
