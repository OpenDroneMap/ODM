# Metal acceleration for Root DSP-SIFT

The optional Apple silicon backend accelerates feature detection and
description in the pinned OpenSfM used by this ODM checkout. It requires
a native macOS 14 or later build, Xcode Command Line Tools, and the
OpenSfM sources installed by SuperBuild.

## Build and use

Run the following command from the ODM root outside the Pixi shell.

```sh
./scripts/build-metal-features.sh
```

The script checks the pinned OpenSfM sources, builds a private copy of
the required VLFeat routines, and runs native and Python comparisons
with the CPU reference before installing
`SuperBuild/install/lib/libodm_features.dylib`. Rebuild after cleaning
SuperBuild, updating OpenSfM, or changing the feature backend. The
installed OpenSfM checkout and Python extension stay unchanged.

Add `--metal-features` to a normal ODM run using `--feature-type dspsift`.
For example, with images in a new project named `survey`, run

```sh
pixi run --locked odm -- --project-path ~/Downloads/odm survey \
  --feature-type dspsift --metal-features --max-concurrency 8
```

Omit the flag for the normal CPU path. Either `--no-gpu` or a nonempty
`ODM_NO_GPU` disables this backend. Other feature types are unchanged.

Look for `Metal Root DSP-SIFT` in the detection log. The summary counts
images with GPU descriptors, descriptor rows, GPU Gaussian levels, CPU
checks near rounding boundaries, full CPU image retries or unsupported
inputs, and images with no keypoints. OpenSfM may reuse valid feature
files on resumed jobs. A zero GPU count can indicate cached results.
Use fresh copies of the project in separate directories for benchmarks.

## Work distribution and limitations

- VLFeat selects the scale-space octaves and smoothing widths. Metal
  performs the two Gaussian passes for large levels. Small levels stay
  on the CPU to avoid command overhead. If a dispatch fails, VLFeat
  recomputes that level on the CPU using the original source pixels.
- CPU code retains the difference-of-Gaussians extrema search, threshold
  adaptation, orientation assignment, sorting, and extraction of the
  ten transformed patches for each selected point.
- Metal computes patch gradients and all 128 histogram bins with two
  normalization passes. Two buffers per worker allow CPU patch sampling
  to overlap GPU processing. CPU code pools the domain scales, applies
  the square root and quantizes the descriptor. For values within 0.0001
  of a half-integer before rounding, the CPU recomputes the whole row
  using VLFeat.
- This path supports single-channel 8-bit images at least 32 pixels on
  each side, up to 64 million pixels, and 1 to 100,000 requested features.
  It requires Root DSP-SIFT. A failed descriptor command discards the
  partial arrays and retries the image with installed OpenSfM. Feature
  matching, camera estimation, and dense reconstruction are separate.
- The rounding check is a safeguard. It cannot guarantee identical
  results on every image, compiler, or GPU. The speed of the whole job
  also depends on image decoding, matching, and other stages.

## Verify

The portable tests check opt-in behavior, disabling, unsupported inputs,
invalid outputs, and fallback. The build also tests Gaussian values
against VLFeat, in-place filtering, odd dimensions, partial batches,
flat images, and concurrent worker threads. To run the Python checks
again and compare specific photographs with the CPU, use

```sh
pixi run --locked test -- mac_features
pixi run --locked python scripts/smoke_metal_features.py image1.jpg image2.jpg
```

The optional image check uses a 4,032-pixel processing size and up to
10,000 points per image. It compares every point and descriptor, rejects
a CPU fallback, and writes no survey data. Timings exclude reading,
grayscale conversion, resizing, matching, and reconstruction.

The VLFeat license is in [VLFeat-COPYING](../opendm/metal/VLFeat-COPYING).

The CPU reference is OpenSfM’s `opensfm/src/lib/features/src/dspsift.cc`
at revision `118771173cdf2ece8869f8b4e363d56a3d0b0c5c`. Its detector
configuration follows Piero Toffanin’s adaptation of COLMAP (copyright
2023, ETH Zurich and UNC Chapel Hill, new BSD license).
