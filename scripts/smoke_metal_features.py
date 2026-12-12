"""Compare real Metal DSP-SIFT dispatches with the installed OpenSfM detector."""
import argparse
import os
from pathlib import Path
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from opendm import mac_features
sys.path.insert(0, str(mac_features.INSTALL / "bin" / "opensfm"))
from opensfm import features, io


CONFIG = dict(feature_root=True, dspsift_peak_threshold=.006, dspsift_edge_threshold=10)


def compare(backend, image, limit):
    start = time.perf_counter()
    expected = features.extract_features_dspsift(image, CONFIG, limit)
    middle = time.perf_counter()
    actual = backend(image, CONFIG, limit)
    elapsed = time.perf_counter() - middle
    for a, b in zip(expected, actual):
        if a.dtype != b.dtype:
            raise AssertionError("Feature array dtype differs")
        np.testing.assert_array_equal(a, b)
    return len(actual[0]), middle - start, elapsed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", type=Path, default=mac_features.LIBRARY)
    parser.add_argument("images", type=Path, nargs="*")
    args = parser.parse_args()
    if os.environ.get("ODM_NO_GPU"):
        parser.error("Unset ODM_NO_GPU to run this hardware test")
    cv2.setNumThreads(1)
    backend = mac_features.DescriptorBackend(mac_features.load(args.library),
                                             features.extract_features_dspsift)
    # Exercise partial batches, both buffer slots, a flat input and concurrent
    # OpenSfM workers. A CPU retry cannot count as a hardware test pass.
    random = np.random.default_rng(105)
    textured = random.integers(0, 256, (925, 1201), dtype=np.uint8)
    n, _, _ = compare(backend, textured, 517)
    if n != 517:
        raise AssertionError("Insufficient keypoints for the double-buffer test")
    compare(backend, np.full((120, 160), 248, dtype=np.uint8), 30)
    arrays = [textured[i::2, ::2] for i in (0, 1)]
    references = [features.extract_features_dspsift(a, CONFIG, 111) for a in arrays]
    with ThreadPoolExecutor(max_workers=2) as workers:
        futures = [workers.submit(backend, a, CONFIG, 111) for a in arrays]
        for expected, future in zip(references, futures):
            for a, b in zip(expected, future.result()):
                np.testing.assert_array_equal(a, b)
    if (backend.gpu_images != 3 or backend.cpu_images or backend.empty != 1
            or not backend.scales or not backend.rechecks):
        raise AssertionError(backend.summary())
    print("Synthetic feature check passed.", backend.summary())

    for index, photo in enumerate(args.images, 1):
        rgb = features.resized_image(io.imread(str(photo)), 4032)
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        n, cpu, gpu = compare(backend, gray, 10_000)
        if not n or backend.gpu_images != 3 + index or backend.cpu_images:
            raise AssertionError(backend.summary())
        print(f"Image {index}, {n} features, CPU {cpu:.3f} s, Metal {gpu:.3f} s", flush=True)
    if args.images:
        print(backend.summary())


if __name__ == "__main__":
    main()
