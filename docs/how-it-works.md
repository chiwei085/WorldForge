# How it works

`wf reconstruct` compiles a set of spatial observations into a world. Every observation carries its
recording and camera identity, color, corrected depth, intrinsics, uncertainty and pose in a common frame.

## Observation sources

`Observations` in `src/observe/observation.cppm` combines replayable sources, each with a coordinate transform and
camera calibration. RTAB-Map provides one such source. Scaling and range filtering happen before any
alignment, reconstruction, texture or residual calculation. All commands use the same observations.

For independently mapped recordings (`--add`), SIFT features from all cameras are matched between pairs
of recordings. RANSAC fits yaw and 3D translation at a tolerance of twice the voxel size. Reliability uses
distinct spatial support, fit error at the requested resolution, and competing transforms supported by
different correspondences. The strongest
reliable overlaps place the recordings in a common frame, including recordings connected through an
intermediate map. Inconsistent overlap loops and disconnected recordings are reported as errors.
Recordings already in the same frame can use `--aligned`.

For heterogeneous rigs or externally known poses, `--source-config` accepts a whitespace-delimited text
file with the following records. Recording indices start at zero (the main database, then each `--add`).
Camera indices are local to the recording. `#` starts a comment.

```text
# camera RECORDING CAMERA SCALE DEPTH_NOISE MAX_DEPTH_M
camera 1 0 1.02 0.002 8
camera 1 1 0.94 0.0015 inf
# pose RECORDING ROW_MAJOR_3X4 (world_from_source)
pose 1 1 0 0 2.5  0 1 0 -1  0 0 1 0.2
```

Camera records override the shared rig settings. Pose records supply an externally known rigid transform;
recordings without a pose are registered automatically unless `--aligned` is given. Pose 0 defaults to
identity. Output is in metres in the placed recordings' z-up common frame.

## Reconstruction stages

1. **Evidence** (`src/fusion/evidence.cppm`): an allocation pass builds a sparse forest of dyadic octrees using
   the depth images' min/max pyramids. A replay follows the original measurement rays through the
   adaptive leaves. Each view contributes its ray nearest the leaf centre. The signed
   distance is the weighted median over the views, with space seen free beyond the band counting as
   +truncation, so a few reflections that overshoot or views that disagree do not move it. Its sign says whether the
   voxel is free or solid, so the visual mesh and the collider agree on where a surface is; a voxel stays unknown
   until a correct reading is more likely than not. A centre ray can miss a surface that occupies only part of
   its voxel. A further observation pass proposes measured surface locations in half-voxel cells where
   the centre evidence does not already describe a surface. Readings that the fused surface already explains within
   their noise neither propose nor support one: noise carries them into the voxel before a wall. A further pass evaluates each location
   against the original depth images: depth near the location supports it, depth beyond it contradicts
   it, and occlusion or missing depth provides no vote. A supported location requires more confidence
   than contradiction and spatial spread of supporting camera positions of at least one voxel (twice the weighted
   positional standard deviation). The voxel then
   represents the supported surface in both visual and collision geometry. After fusion, uniform free
   subtrees and locally affine surface subtrees are merged when their finer occupancy and distances can
   be preserved. This uses the same evidence for walls, furniture and elevated structures.
2. **Reconstruction** (`src/build/reconstruction.cppm`): the free space reachable from the cameras, above
   the floor under the lowest camera, closed into a watertight triangle mesh by Marching Cubes, as
   Curless & Levoy (1996) fill holes. Crossings are placed by the signed distances; faces against
   measured surface are `observed`, the rest `inferred`. Columns that never saw their ceiling take the
   nearest ceiling that was seen. Hole fillers plug holes in measured surfaces, so a closed piece without any measured
   surface, such as a pocket that no ray crossed, is removed. Topology uses a bit-packed finest lattice with shared samples across
   octree boundaries. Topology-preserving edge contractions run least error first (Garland and Heckbert, 1997),
   where the error is the largest distance to the original planes (Ronfard and Rossignac, 1996), within the local
   measurement precision. This reduces mesh density on simpler geometry while
   preserving evidence labels.
3. **Texture** (`src/build/texture.cppm`): each observed face is painted from the views that see it,
   exposure-equalised. Projected texture tiles scale with the face’s available image detail.
   Inferred faces take the nearest colour and use one interior color texel with a border.
4. **Collision** (`src/build/collision.cppm`), after Wanderland (arXiv 2511.20620): `/World/Collision` is
   Marching Cubes over the truncated signed distance field, as nvblox and voxblox mesh depth-camera
   maps, with connected pieces of fewer than 50 triangles dropped unless they stand on the floor and rise above
   its noise. Noisy views agree by chance often enough that loose specks would otherwise stop a robot in mid-floor; the
   price is that small parts seen without what holds them, such as leaves, are lost.
   Misaligned views see one floor at several heights a few centimetres apart, which would leave steps for wheels.
   Following Dzitsiuk et al. (ICRA 2017, eq. 8), distances near the floor that agree with the floor's height to
   within the truncation (√3 voxels, 8.7 cm at the default 5 cm) are replaced by the distance to it. The floor
   is horizontal, at the height that most of the surface near it lies within half a voxel of. It is the lowest large
   horizontal surface below the cameras, not the largest, which may be a table or a sofa: the lowest peak of open surface
   per layer with at least half as much as the highest. Reflections below a floor spread thinly over many layers.
   The same resolution-aware edge contractions are applied to the collider. `/World/Ground` is the same floor
   under the whole mesh, since the surface is open where the floor was not seen.

The scene is built from the sensor data alone: nothing in it depends on the platform that carried the
cameras.

## Resolution and uncertainty

`--voxel` is the finest requested cell edge length, `h0`. The octree has dyadic scales
`h(l) = 2^l h0`. A surface observation has a pixel footprint approximately
`z / min(fx, fy)` and depth standard deviation `k z^2`. Allocation selects a scale
that fits its footprint and noise, with surface cells up to eight times the requested finest size.
Fully observed free cells can be up to 32 times the finest size.

Each view projects a node's bounding cube into its depth image. A min/max depth pyramid supplies a
conservative depth interval, and an integral image gives exact pixel validity in the projected rectangle.
Space completely in front
of the measurements, with a margin for the fusion band and noise, needs no further subdivision.
Surface regions and mixed observed/unknown boundaries are subdivided according to measurement scale.
Free-space proof may eliminate unnecessary subdivisions, except where another observation requires
surface detail. The complete allocation is made before fusion, independent of recording order.
Fusion uses all cores, or as many threads as `--jobs` allows: views are read a batch at a time, each view
selects its readings on its own, and separate parts of the tree take them in view order, so the result does
not depend on the number of threads.
This follows the sensor-scale fusion of Vespa et al. (2019) and the free-space allocation of Funk et al.
(2021). The tree stores compact node indices and allocates full evidence records for measured leaves.

The reading weight is the probability that its error stays within the local cell; the signed-distance
band and trusted range also use the local cell size. Coarser readings in fine regions provide fallback
evidence only where no compatible fine measurement exists, so they cannot wash out confirmed fine
details. Signed-distance gradients interpolate within a coarse leaf for a common conforming contour.
The post-fusion affine merge preserves the occupancy of every finest sample and bounds the
signed-distance approximation error to one quarter of the requested finest cell size. Readings beyond
even the coarsest surface’s trusted range clear only as far as the finest trusted range.

Sub-voxel surface evidence preserves occupied regions at the requested resolution. It cannot recover
their exact cross-section below their local resolution. The additional passes require replayable recordings, and
inconsistent camera poses or a biased depth model can still produce incorrect surface evidence.

The initial contour and floor/ceiling topology still sample the finest lattice. Free-space masks use
one bit per finest cell and mesh extraction visits boundary cubes, but work can still grow with the
requested finest resolution. A fully hierarchical contour and topology implementation would remove
this remaining cost. Reconstruction records observed cells, equivalent finest cells, occupied/free volume
and the resolution histogram in USD provenance, available through `wf inspect scene.usda`.

## Inspecting a reconstruction

A USD carries the resolved source calibration, source-to-world poses, input fingerprints, reconstruction settings,
representative camera poses and a uniform visual-face precision primvar. `inspect`, `preview`, `residual` and
`compare` share a scene reader that composes layers as OpenUSD does. The CPU rasterizer clips triangles at the near plane and uses
perspective-correct interpolation, so saved-scene residuals and preview depth use the same projection convention.
Residual compares actual exported geometry against calibrated observations, using the face precision as the local
resolution estimate. Comparisons sample common camera rays and report coverage and depth differences.

The fusion cache retains measured leaf evidence and resolved observation placement. It is keyed by the engine,
ordered source fingerprints and fusion settings; a ceiling change can reuse it. Stable spatial leaf
iteration keeps later meshing independent of cache restoration order.
