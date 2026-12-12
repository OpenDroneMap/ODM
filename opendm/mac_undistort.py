"""Apple Silicon fast paths for temporary, undistorted RGB images."""
import ctypes
import os
import threading
from contextlib import contextmanager

import numpy as np
import rasterio

from opendm import context, log
from opendm.gpu import gpu_disabled_by_user_env
from opensfm.io import IoFilesystemDefault


class MacImageIO(IoFilesystemDefault):
    """Use low-cost lossless compression for OpenSfM's intermediate TIFFs."""
    @classmethod
    def imwrite(cls, path, image):
        if (str(path).lower().endswith(('.tif', '.tiff')) and image.ndim == 3
                and image.shape[2] == 3 and image.dtype.name == 'uint8'):
            try:
                with rasterio.open(path, 'w', driver='GTiff', width=image.shape[1],
                                   height=image.shape[0], count=3, dtype='uint8',
                                   compress='ZSTD', zstd_level=1, predictor=2,
                                   interleave='pixel', blockysize=512) as dst:
                    dst.write(image.transpose(2, 0, 1))
                return
            except rasterio.errors.RasterioError as exc:
                log.ODM_WARNING("Cannot write ZSTD TIFF, using the standard writer: %s" % exc)
        super().imwrite(path, image)


def load_metal():
    """The optional library has no effect on CUDA detection in later stages."""
    path = os.path.join(context.superbuild_path, "install", "lib", "libodm_remap.dylib")
    try:
        kernel = ctypes.CDLL(path).odm_metal_remap
    except (OSError, AttributeError) as exc:
        log.ODM_INFO("Metal remap unavailable, using OpenCV (%s)" % exc)
        return None
    kernel.argtypes = [ctypes.c_void_p] * 4 + [ctypes.c_int] * 2
    kernel.restype = ctypes.c_int
    return kernel


class RemapBackend:
    """OpenCV interface used only by OpenSfM's threaded undistortion pass."""
    def __init__(self, cv, kernel):
        self.cv = cv
        self.kernel = kernel
        self.lock = threading.Lock()
        self.gpu_slot = threading.Lock()
        self.maps = None
        self.cpu_count = 0
        self.count = 0

    def __getattr__(self, attr):
        return getattr(self.cv, attr)

    def remap(self, src, map1, map2, interpolation, *args, **kwargs):
        if (args or kwargs or interpolation not in
                (self.cv.INTER_AREA, self.cv.INTER_LINEAR)
                or not isinstance(src, np.ndarray) or src.dtype != np.uint8
                or src.ndim != 3 or src.shape[2] != 3 or not src.flags.c_contiguous
                or not all(isinstance(m, np.ndarray) and m.shape == src.shape[:2]
                           and m.dtype == np.float32 for m in (map1, map2))):
            return self.cv.remap(src, map1, map2, interpolation, *args, **kwargs)

        # OpenSfM shares immutable, column-major maps across frames. Convert
        # once per camera, retaining only the last pair to bound memory use.
        with self.lock:
            if self.maps is None or self.maps[0] is not map1 or self.maps[1] is not map2:
                self.maps = (map1, map2, np.ascontiguousarray(map1), np.ascontiguousarray(map2))
            x, y = self.maps[2:]
            kernel = self.kernel
        # Keep the GPU busy without queueing every worker behind it. Other
        # frames use the same cached maps and OpenCV's single-threaded path.
        if kernel is not None and self.gpu_slot.acquire(blocking=False):
            try:
                dst = np.empty_like(src)
                status = kernel(src.ctypes.data, x.ctypes.data, y.ctypes.data, dst.ctypes.data,
                                src.shape[1], src.shape[0])
                if status == 0:
                    self.count += 1
                    return dst
                log.ODM_WARNING("Metal remap failed (status %d), using OpenCV" % status)
                self.kernel = None
                del dst
            finally:
                self.gpu_slot.release()
        with self.lock:
            self.cpu_count += 1
        return self.cv.remap(src, x, y, interpolation)


_backend_lock = threading.Lock()


@contextmanager
def mac_undistortion(ds, no_gpu):
    """Scope the adapter to one OpenSfM pass, leaving shared cv2 unchanged."""
    from opensfm import undistort
    kernel = None if no_gpu or gpu_disabled_by_user_env() else load_metal()

    # OpenSfM exposes an image filter but no remap hook. Only substitute
    # its module-local OpenCV reference while that pass owns its worker pool.
    with _backend_lock:
        cv = undistort.cv2
        backend = RemapBackend(cv, kernel)
        original_handler = ds.io_handler
        ds.io_handler = MacImageIO()
        undistort.cv2 = backend
        try:
            yield
        finally:
            undistort.cv2 = cv
            ds.io_handler = original_handler
            log.ODM_INFO("RGB lens correction: %d Apple Metal, %d CPU with cached maps" %
                         (backend.count, backend.cpu_count))
