"""Opt-in Root DSP-SIFT acceleration inside one OpenSfM worker process."""
import ctypes
import os
from pathlib import Path
import platform
import runpy
import sys
import threading

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
INSTALL = ROOT / "SuperBuild" / "install"
LIBRARY = INSTALL / "lib" / "libodm_features.dylib"


def enabled():
    return (os.environ.get("ODM_METAL_FEATURES") == "1" and not os.environ.get("ODM_NO_GPU")
            and sys.platform == "darwin" and platform.machine() == "arm64")


def unsupported_reason(config_file):
    """Check the resolved project settings, including BOW's automatic HAHOG choice."""
    from opensfm.config import load_config_from_fileobject

    try:
        with open(config_file) as stream:
            config = load_config_from_fileobject(stream)
    except OSError as error:
        return "cannot read the OpenSfM configuration (%s)" % error
    feature = str(config.get("feature_type")).upper()
    if str(config.get("matcher_type")).upper() in ("WORDS", "BOW"):
        return "BOW matching uses HAHOG features"
    if feature != "DSPSIFT" or not config.get("feature_root"):
        return "requires Root DSP-SIFT (OpenSfM selected %s)" % feature
    return None


def load(path=LIBRARY):
    kernel = ctypes.CDLL(str(path)).odm_dspsift_v2
    kernel.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                       ctypes.c_float, ctypes.c_float, ctypes.c_void_p, ctypes.c_void_p,
                       ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int)]
    kernel.restype = ctypes.c_int
    return kernel


class DescriptorBackend:
    """OpenSfM runs image workers on threads. Only the counters are shared."""

    def __init__(self, kernel, cpu):
        self.kernel = kernel
        self.cpu = cpu
        self.lock = threading.Lock()
        self.gpu_images = self.rows = self.rechecks = self.scales = self.cpu_images = self.empty = 0

    def __call__(self, image, config, features_count):
        if (config.get("feature_root") and image.dtype == np.uint8
                and (image.ndim == 2 or (image.ndim == 3 and image.shape[2] == 1))
                and min(image.shape[:2]) >= 32 and image.size <= 64_000_000
                and isinstance(features_count, int) and 0 < features_count <= 100_000):
            try:
                result = self._extract(image, config, features_count)
            except (MemoryError, OSError, ctypes.ArgumentError):
                result = None
            if result is not None:
                return result
        with self.lock:
            self.cpu_images += 1
        return self.cpu(image, config, features_count)

    def _extract(self, image, config, limit):
        image = np.ascontiguousarray(image)
        h, w = image.shape[:2]
        points = np.empty((limit, 4), dtype=np.float32)
        descriptors = np.empty((limit, 128), dtype=np.uint8)
        rechecked = ctypes.c_int()
        levels = ctypes.c_int()
        n = self.kernel(image.ctypes.data, w, h, limit,
                        config["dspsift_peak_threshold"], config["dspsift_edge_threshold"],
                        points.ctypes.data, descriptors.ctypes.data, ctypes.byref(rechecked),
                        ctypes.byref(levels))
        # Discard both outputs on failure, even if previous batches succeeded.
        if not (0 <= rechecked.value <= n <= limit) or levels.value < 0:
            return None
        xy = np.rint(points[:n, :2])
        if (not np.isfinite(points[:n]).all() or (xy < 0).any()
                or (xy[:, 0] >= w).any() or (xy[:, 1] >= h).any()):
            return None
        with self.lock:
            self.scales += levels.value
            if n:
                self.gpu_images += 1
                self.rows += n
                self.rechecks += rechecked.value
            else:
                self.empty += 1
        return points[:n], descriptors[:n]

    def summary(self):
        return (f"Metal Root DSP-SIFT: {self.gpu_images} GPU images, {self.rows} descriptor rows, "
                f"{self.scales} GPU Gaussian levels, {self.rechecks} CPU quantization rechecks, {self.cpu_images} CPU images, "
                f"{self.empty} empty images")


def main():
    # OpenSfM has no DSPSIFT backend hook. Override only its module-local
    # extractor, in the same child process that runs detect_features.
    package = INSTALL / "bin" / "opensfm"
    sys.path.insert(0, str(package))
    from opensfm import features

    backend = None
    if enabled():
        try:
            kernel = load()
        except (OSError, AttributeError) as error:
            print(f"Metal Root DSP-SIFT unavailable, using CPU ({error})", flush=True)
        else:
            backend = DescriptorBackend(kernel, features.extract_features_dspsift)
            features.extract_features_dspsift = backend
    try:
        runpy.run_path(str(package / "bin" / "opensfm_main.py"), run_name="__main__")
    finally:
        if backend is not None:
            features.extract_features_dspsift = backend.cpu
            print(backend.summary(), flush=True)


if __name__ == "__main__":
    main()
