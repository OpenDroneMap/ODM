# Processing RGB surveys on Apple silicon

Use the native arm64 build. Choose a worker limit with `--max-concurrency`.
This controls the stages that expose a thread or worker budget. It does not
pin processes to cores or guarantee that every stage uses that many threads.

## Optional Metal lens correction

After building ODM, run the following from the checkout, outside the Pixi
shell, using Apple's command line tools. This optional library targets macOS
14 or later.

```sh
./scripts/build-metal-remap.sh
pixi run --locked test
```

The script builds `SuperBuild/install/lib/libodm_remap.dylib`. Repeat it
after cleaning the install directory or changing the Metal code. A checkout
without this library uses OpenCV.

During OpenSfM undistortion, look for `RGB lens correction` in the log to
see how many images used the GPU. A cached run can skip this stage entirely.
A single Metal job can run alongside the CPU workers. Only packed 8-bit RGB
images with matching map dimensions and supported interpolation qualify.
Masks, other formats and failed dispatches go to OpenCV. Use `--no-gpu` or
set `ODM_NO_GPU=1` to bypass Metal. Both paths cache contiguous mapping
arrays for the most recent camera and use lossless ZSTD compression for the
temporary RGB TIFFs on Apple silicon. Readers of those intermediates need
ZSTD support. Test the pipeline if using a custom OpenCV or TIFF build.

## Optional Metal reconstruction stages

On a native Apple silicon installation with the pinned dependencies, build
the components you want from the checkout, outside a Pixi shell.

```sh
./scripts/build-metal-features.sh
./contrib/metal-depth/build.sh
./contrib/metal-texture/build.sh
```

If the Conda linker requires an older, installed SDK, see the
[depth build instructions](../contrib/metal-depth/README.md). Rebuild the
optional components after changing the corresponding source or dependencies.
The two native applications are separate from the standard SuperBuild binaries.

Use a new project with its own `images/` directory for a comparison.
The following example enables all four experimental options.

```sh
pixi run --locked odm -- --project-path ~/Downloads/odm survey-metal \
  --max-concurrency 8 --feature-quality ultra --pc-quality ultra \
  --metal-features --metal-depth --metal-fusion --metal-texture
```

| Switch | Accelerated work | Log evidence |
| --- | --- | --- |
| [`--metal-features`](metal-features.md) | Gaussian filtering and DSP-SIFT descriptors with the default `dspsift` feature type | `Metal Root DSP-SIFT` |
| [`--metal-depth`](../contrib/metal-depth/README.md) | Multiview depth and normal search, refinement and geometric checks | `Metal multiview solve` |
| [`--metal-fusion`](../contrib/metal-depth/README.md) | Weighted reconstruction of positions, normals and colors with the default `fuse` filter | `Metal fusion reduced` |
| [`--metal-texture`](../contrib/metal-texture/README.md) | RGB8 view gradients and atlas padding | `Metal texture gradient` and `Metal texture padding` |

Each flag is independent. Requesting an unavailable component logs a
warning and leaves that part on the CPU. Native code can also fall back
for individual inputs. Check the actual dispatch counts and fallback messages.
Matching, bundle adjustment, depth association, meshing, view selection,
seam optimization and encoding continue to use the CPU.

Use `--no-gpu` for the CPU control, including lens correction. A nonempty
`ODM_NO_GPU` disables the Metal paths too. Keep all other settings and
input files identical. Changes to these four options can rerun the affected
stages in a cached project. Avoid reusing a project for timing tests.

Metal depth search changes the order of candidate testing. Expect different
geometry, especially at edges and on uniform surfaces. Compare a CPU repeat,
check coverage and validate dimensions against independent measurements
before relying on the result for design. See also the
[camera and ground checks](camera-ground-checks.md).

## Lossless texture PNGs

The patched texture writer defaults to PNG compression level 1 on Apple
silicon and 6 on other platforms. This affects the size and encoding time
of RGB texture atlases. It leaves the mesh, material references, decoded
pixels and intermediate TIFF settings unchanged. The MVE writer now writes
one PNG end marker.

Set `ODM_TEXTURE_PNG_LEVEL=6` before the ODM command to favor smaller files.
A single digit from 0 to 9 is accepted. An invalid value falls back to the
platform default with a warning. Only newly written textures are affected.
An existing model does not need reprocessing. To check a fresh native build,
run `pixi run --locked python scripts/smoke_texture_png.py`. This test also
checks the decoded pixels, material references, geometry and PNG checksums.

## Higher-resolution depth maps

For an 8064 × 6048 survey, `--pc-quality ultra` targets a depth map width
of 2016 pixels. The optional `--pc-quality ultra-plus` removes the extra
downscale for cameras above 42 megapixels, targeting 4032 pixels here.
For images at or below 42 megapixels the two choices set the same target.
Actual depth dimensions also depend on the available undistorted images
and OpenMVS. Existing defaults are unchanged.

Doubling both dimensions quadruples the pixel count. Expect more memory,
temporary disk usage and processing time. Test a representative subset and
compare against independent measurements. Extra points alone do not
establish accuracy or recover textureless surfaces. If resources are tight,
use `--pc-quality ultra`. Map and elevation grid resolutions are separate,
in centimetres per pixel, and can be limited by estimated ground sampling
distance.

When adding a flight, create a fresh project with all the original images.
If intentionally replacing an existing project's results after changing
its image set, use `--rerun-from dataset` only after preserving any results
you need.
