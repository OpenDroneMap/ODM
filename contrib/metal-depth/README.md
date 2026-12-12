# Metal depth-map experiment

This is a standalone macOS benchmark for ODM's pinned OpenMVS v2.4.0-odm.2.
It does not replace the normal DensifyPointCloud executable. No setting in
the production ODM command is changed.

The experimental solver runs the per-pixel PatchMatch search in Metal.
The CPU prepares the scene, cameras, masks and resolution pyramid. The GPU
computes bilateral patch weights, scores candidate planes against multiple
views, propagates estimates, refines depth and normals, checks geometric
consistency and converts the final matching costs to confidence. The CPU
still filters and fuses the resulting maps and writes the point cloud.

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
set. Use the benchmark driver below to select a path.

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
