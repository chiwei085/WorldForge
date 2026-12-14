# How it works

`wf reconstruct` runs four stages over the database's views (colour, depth, intrinsics and optimized
poses).

1. **Evidence** (`src/evidence.cppm`): every view measures every voxel centre it sees once, as the
   signed distance to the surface along the ray nearest the centre (averaged by inverse variance;
   space seen free beyond the band is +truncation). A voxel is free or solid by the side most views
   saw its centre on (the sign of the median, robust to reflections that overshoot), and unknown until
   a correct reading is more likely than not.
2. **Reconstruction** (`src/reconstruction.cppm`): the free space reachable from the cameras, above
   the floor under the lowest camera, closed into a watertight triangle mesh by Marching Cubes, as
   Curless & Levoy (1996) fill holes. Crossings are placed by the signed distances; faces against
   measured surface are `observed`, the rest `inferred`. Columns that never saw their ceiling take the
   nearest ceiling that was seen.
3. **Texture** (`src/texture.cppm`): each observed face is painted from the views that see it,
   exposure-equalised. Inferred faces take the nearest colour.
4. **Collision** (`src/collision.cppm`), after Wanderland (arXiv 2511.20620): `/World/Collision` is
   Marching Cubes over the truncated signed distance field, as nvblox and voxblox mesh depth-camera
   maps, with connected pieces of fewer than 50 triangles dropped. `/World/Ground` is the floor plane
   under it, fitted by RANSAC (RTAB-Map's `util3d::extractPlane`), since the surface is open where the
   floor was not seen.

The scene is built from the sensor data alone: nothing in it depends on the platform that carried the
cameras.

## What the two inputs determine

The voxel size and the sensor's depth noise are the only inputs. The reading weight is the
probability that its error stays within a voxel; surfaces are placed out to the depth where the noise
outgrows the fusion band (the voxel diagonal); and rays are sampled at two per voxel.
