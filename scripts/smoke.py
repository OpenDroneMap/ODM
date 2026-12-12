#!/usr/bin/env python3
"""Smoke-test an ODM install: the CLI runs and core libraries import.
"""
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def check_meshing_tools_load():
    # Launching a binary surfaces a library it can't resolve via rpath, which
    # aborts before the banner prints. Windows resolves DLLs via PATH instead.
    if sys.platform == "win32":
        return
    bin_dir = os.path.join(ROOT, "SuperBuild", "install", "bin")
    env = os.environ.copy()
    if sys.platform == "darwin":
        # Pixi's fallback library paths can hide missing LC_RPATH entries.
        env.pop("DYLD_LIBRARY_PATH", None)
        env.pop("DYLD_FALLBACK_LIBRARY_PATH", None)
    for name, args, banner in (
        ("DensifyPointCloud", ["--help"], "OpenMVS"),
        ("ReconstructMesh", ["--help"], "OpenMVS"),
        ("PoissonRecon", [], "Usage:"),
    ):
        proc = subprocess.run(
            [os.path.join(bin_dir, name), *args], capture_output=True, text=True, env=env,
        )
        if banner not in proc.stdout:
            sys.exit("smoke failed: %s did not load\n%s" % (name, proc.stderr.strip()))


def main():
    for tool in ("pdal", "untwine"):
        if shutil.which(tool) is None:
            sys.exit("smoke failed: required executable not found on PATH: %s" % tool)

    check_meshing_tools_load()

    # Importing opendm.context wires up the opensfm sys.path and, on Windows,
    # the DLL search dirs + GDAL/PROJ/PDAL env that the imports below need.
    import opendm.context  # noqa: F401

    subprocess.run(
        [sys.executable, os.path.join(ROOT, "run.py"), "--help"],
        check=True, stdout=subprocess.DEVNULL,
    )

    from opensfm import io, pymap  # noqa: F401
    from osgeo import gdal
    import cv2
    import pdal

    print("smoke ok", gdal.__version__, cv2.__version__, pdal.__version__)


if __name__ == "__main__":
    main()
