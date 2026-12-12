# Metal depth estimation and point fusion

This optional macOS executable targets ODM's pinned OpenMVS v2.4.0-odm.2.
Use `--metal-depth` and/or `--metal-fusion` on the
[normal ODM command](../../docs/apple-silicon.md), or run the separate
benchmark below. The standard DensifyPointCloud installation stays in place.

The experimental solver runs the per-pixel PatchMatch search in Metal.
The CPU prepares the scene, cameras, masks and resolution pyramid. The GPU
computes bilateral patch weights, scores candidate planes against multiple
views, propagates estimates, refines depth and normals, checks geometric
consistency and converts the final matching costs to confidence. The CPU
filters the resulting maps and writes the point cloud.

In the last three geometric propagation sweeps, four agreeing neighbors can
propose an additional local plane. Tests on projected depth and normal
agreement limit proposals near discontinuities. Every proposal must improve
the multiview score. There is no postprocessing blur.

With `--metal-fusion`, OpenMVS retains the sequential ownership, visibility,
occlusion and track decisions. Metal backprojects the accepted observations
and reduces the weighted positions, normals and colors in batches. The
reduction uses a local origin to limit single-precision error. Expect small
rounding differences. This path requires the `fuse` filter and color and
normal data. A failure leaves the current and subsequent batches on the
CPU. Check the `Metal fusion reduced` count and look for fallback warnings.

The GPU processes alternating checkerboard colors instead of the CPU's
zigzag order. Neighbor reads always cross colors. The first search step
also tests distant candidates along each axis. After the random search,
three local propagation sweeps spread estimates at each photometric scale
and six follow each geometric iteration. The GPU has a deterministic
per-pixel random sequence. Expect different depth and validity maps from
the CPU, including at edges and in low-texture areas. Validate the geometry
before considering these outputs for measurements.

## Build

From a native arm64 ODM checkout with the Pixi environment already installed,
run this command outside the Pixi shell. Xcode command line tools and a
Metal device with unified memory are required. The target is macOS 14 or
newer. The script downloads two pinned public source trees, checks their
commit IDs, runs numerical tests, and builds only the densifier and its
dependencies. It removes the temporary build directory on exit.

```sh
./contrib/metal-depth/build.sh
```

If the conda toolchain needs an older installed macOS SDK, set `SDKROOT`
and `CONDA_BUILD_SYSROOT` to the same supported SDK path before running it.
For example, with the 26.5 Command Line Tools SDK installed, use

```sh
sdk=/Library/Developer/CommandLineTools/SDKs/MacOSX26.5.sdk
SDKROOT="$sdk" CONDA_BUILD_SYSROOT="$sdk" ./contrib/metal-depth/build.sh
```

The isolated executable lives in `contrib/metal-depth/build/`.

The native tests compare weights with scalar calculations, recover a
front-facing and a tilted plane from sparsely seeded synthetic stereo
pairs, and check masks, borders, normals, repeatability and fallback.
A separate three-view check introduces an inconsistent depth map and
inverted image to verify geometric penalties, aggregation and the effect
of a coarse depth prior in low-contrast areas.

The standalone binary uses the CPU when launched directly with no mode
set. Use the benchmark driver below to select a path. Add `--metal-fusion`
to include the optional GPU reduction on Metal trials. Internally this
sets `ODM_METAL_FUSION=1` for the accelerated executable.

| Driver option | Binary environment value for `ODM_METAL_DEPTH` | Work on the GPU |
| --- | --- | --- |
| `--backend solve` (benchmark default) | `solve` | Full per-pixel search and geometric checks |
| `--backend audit` | `audit` | Same solver with sampled CPU score comparisons |
| `--backend weights` | `1` | Reference patch weights only |

A nonempty `ODM_NO_GPU` disables Metal. The solver checks the pinned layout,
image storage, intrinsics, up to 16 target views per map and allocation
limits. It validates returned planes and scores before copying results
back. On an unsupported job or a failed solve, OpenMVS retries that scale
on the CPU. A fallback or a missing stage invalidates the benchmark.

Run the portable map-reader and trial checks independently with
`pixi run --locked python -m unittest discover -s contrib/metal-depth`.
They use synthetic maps and do not require a GPU.

## Compare

Use a small, separate metric OpenMVS export with absolute image paths and
a new output directory. Keep both paths outside the original survey's
output folders. Example with 8064-pixel-wide input images in a test project
called `depth-test` under the ODM data directory.

```sh
pixi run --locked python contrib/metal-depth/benchmark.py \
  ~/Downloads/odm/depth-test/opensfm/undistorted/openmvs/scene.mvs \
  ~/Downloads/odm/depth-test/trials --workers 8 --level 3
```

The benchmark runs CPU, Metal, Metal, CPU with identical settings. Level
3 targets 1008 pixels on the long side for these images. Level 2 targets
2016 and level 1 targets 4032. Timings include reading, estimation and
fusion. The benchmark retains the individual clouds, depth maps, logs
and timings. For each depth map the driver checks three photometric
scales and two geometric stages. A stage includes multiple GPU dispatches.
The audit also records how often the initial scores for the same proposed
plane cross the matching threshold, plus any differences in pixel eligibility.
Audit timing includes CPU reference work and additional memory.

Budget several GB even for small scenes. The comparison
pools common valid pixels in memory for exact quantiles. Use small sets.

For two existing runs, compare only their `.dmap` directories with
`pixi run --locked python contrib/metal-depth/compare_depths.py RUN_A RUN_B`.
The script verifies camera poses and grids, checks valid area and overlap,
reports absolute differences in camera-space depth and estimates local
surface variation. For the latter it predicts centre depth from four
neighbours using inverse depth. It samples every fourth centre on both axes,
requiring valid depths and less than 2% change to all four neighbours in
both maps. That metric is sensitive to surface shape as well as noise.
It cannot establish absolute accuracy. Compare CPU repeats first because
the randomized multithreaded solver can yield different depths between runs.
Keep the production solver for measurements unless independent checks
support a change.

## Compare two complete surveys

Run two fresh metric ODM projects with identical images and settings. Use
`--no-gpu` for the first project and select the desired Metal flags for
the second. Keep intermediate files and the default binary FPCFilter
point layout with normals and view counts. Both projects must finish all
13 stages in one run and each have a single reconstructed component.

```sh
pixi run --locked python contrib/metal-depth/compare_surveys.py \
  ~/Downloads/odm/survey-cpu ~/Downloads/odm/survey-metal --samples 160000
```

This read-only diagnostic compares saved features, stage times, camera
centres and filtered clouds. It fits a similarity between common camera
centres and reports its scale. Distances in each role's `nearest_from_other_mm`
are from samples of the other cloud to this cloud. The local plane statistic
is the distance of a point to a plane fitted to its twelve nearest neighbors.
Triples are the median, 95th and 99th percentiles. Point density, real edges,
surface shape, noise and gaps all affect these distances. No external scale
or accuracy reference is assumed.

The script builds a spatial index over one complete cloud at a time. Budget
several GB for large surveys even if the sample count is small. Use a second
CPU run to check repeatability.
