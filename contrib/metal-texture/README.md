# Optional Metal processing for texrecon

Use `--metal-texture` on an Apple silicon Mac to enable two operations
when ODM runs the texturing stage. This requires the separate build below.
With the option omitted, ODM keeps its installed `SuperBuild` binary.

- For RGB8 views, Metal computes luminance and the Sobel gradient used by
  the GMI view quality score. The GPU uses explicit fused operations to
  match this arm64 build. A build test checks every possible RGB8 triple.
- For RGB8 atlases, Metal extends colors around patch edges. Each iteration
  uses only the pixels that were valid before that iteration. Work queues
  contain the current and next border, with one claim per pixel. Tiles
  include a halo large enough for every pass. A small CPU-generated
  lookup table preserves the original floating-point truncation at byte
  boundaries. Valid pixels and the source mask remain unchanged.
- The optional build also copies contiguous patch rows on the CPU. Camera
  projection, view selection, seam optimization, patch packing, PNG/TIFF
  encoding and OBJ/MTL writing stay on the CPU.

## Build and check

Start with a working native Pixi environment and Apple command line tools
on macOS 14 or newer. From the ODM checkout run

```sh
./contrib/metal-texture/build.sh
```

If the Conda linker requires an earlier installed SDK, for example 26.5,
use

```sh
sdk=/Library/Developer/CommandLineTools/SDKs/MacOSX26.5.sdk
SDKROOT="$sdk" CONDA_BUILD_SYSROOT="$sdk" ./contrib/metal-texture/build.sh
```

The script fetches pinned public sources, applies ODM's existing PNG fixes,
builds in a temporary directory and checks the kernels and complete
two-camera texture output. The binary and test helper are saved in
`contrib/metal-texture/build/`. Temporary source and build directories
are removed at exit. Rebuild after moving the checkout or its Pixi environment.

To repeat the checks without rebuilding, run

```sh
./contrib/metal-texture/build/odm_texture_test
pixi run --locked python -B contrib/metal-texture/smoke.py
```

The native test also accepts `--atlas` for a 4096² RGB8 atlas comparison,
or a path to one RGB8 image to compare gradients. Timings are for individual
operations, including data transfers. They do not predict an eight-worker
survey speedup. The Python test checks byte equality of PNG, OBJ and MTL
output with a seam between two views. It requires both kernels to run and
checks the GPU override.

## Verify on a survey

Look for `Metal texture gradient` and `Metal texture padding` with the
actual dimensions in the process output. Cached output can skip texturing.
To compare runs, keep all other options and inputs identical and use
separate project directories. The CLI sets `ODM_METAL_TEXTURE=1` for this
binary. A nonempty `ODM_NO_GPU` or ODM's `--no-gpu` disables it.

Float, 16-bit and non-RGB inputs keep CPU image operations. Atlas padding
above 256 passes also stays on the CPU. An unavailable device, allocation
failure or failed dispatch selects the original CPU calculation and emits
a fallback message for the attempted operation. If a tile fails, CPU edge
padding restarts from the untouched valid seeds and mask. The shared
workspace serializes GPU calls from the OpenMP workers to bound temporary
memory, while CPU work continues on the other threads.
