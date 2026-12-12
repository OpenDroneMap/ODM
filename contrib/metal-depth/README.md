# Metal depth-map experiment

This is a standalone macOS benchmark for ODM's pinned OpenMVS v2.4.0-odm.2.
It does not replace the normal DensifyPointCloud executable. No setting in
the production ODM command is changed.

OpenMVS caches photometric weights for its weighted normalized cross
correlation calculation. This prototype computes that cache in parallel
on Apple silicon. Each reference pixel uses a 5 × 5 sample pattern at a
two-pixel stride. The Metal kernel writes into the existing reference
cache, leaving the CPU to compute any uncached entries. It runs at each
resolution and on geometric passes. Plane scoring, propagation, refinement,
cross-view tests, filtering and fusion still use the CPU. GPU work here is
one component of depth estimation.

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
The isolated executable lives in `contrib/metal-depth/build/`.

The kernel tests cover flat, low-contrast and textured data, bounds, and
a scalar reference calculation. OpenMVS layout checks are compiled into
the prototype. The Metal path is off by default, and used only with
`ODM_METAL_DEPTH=1` on this executable. A nonempty `ODM_NO_GPU` disables it.
Any failed Metal call resets the weight-cache sentinels to select CPU
computation. The benchmark rejects a fallback when timing the GPU path.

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
and timings. Budget several GB even for small scenes. The comparison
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
