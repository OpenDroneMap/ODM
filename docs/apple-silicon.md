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

In the standard ODM pipeline, feature extraction and dense reconstruction
still use the CPU on these machines. A faster remap may have little effect
on overall time when decoding, compression or other stages dominate.

The [standalone Metal depth benchmark](../contrib/metal-depth/README.md)
can also run the per-pixel multiview depth search on Apple silicon. Use a
separate test scene for that experiment. Its parallel search can change
surface detail and coverage. Building it leaves the ODM executable and
survey settings unchanged.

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
