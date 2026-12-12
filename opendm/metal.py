"""Configure the optional Apple silicon builds for a single ODM CLI process."""
import os
import platform
import sys

from opendm import context, log


def depth_binary():
    return os.path.join(context.root_path, "contrib", "metal-depth", "build", "DensifyPointCloud")


def texture_binary():
    return os.path.join(context.root_path, "contrib", "metal-texture", "build", "texrecon")


def configure(args):
    """Resolve CLI flags before comparing saved stage options.

    The native switches are private to the children of this invocation.
    Disabled and unavailable backends have the same value as an absent
    option in an older project's options.json.
    """
    if getattr(args, "no_gpu", False):
        os.environ["ODM_NO_GPU"] = "1"
    disabled = bool(os.environ.get("ODM_NO_GPU"))
    apple = sys.platform == "darwin" and platform.machine() == "arm64"
    features = os.path.join(context.superbuild_path, "install", "lib", "libodm_features.dylib")
    components = [
        ("features", features, getattr(args, "feature_type", None) == "dspsift", "dspsift features", "1"),
        ("depth", depth_binary(), True, "multiview depth estimation", "solve"),
        ("fusion", depth_binary(), getattr(args, "pc_fusion_filter", None) == "fuse", "weighted point fusion", "1"),
        ("texture", texture_binary(), True, "texture processing", "1"),
    ]
    for key, path, applicable, description, mode in components:
        option = "metal_" + key
        requested = getattr(args, option, None)
        reason = None
        if requested:
            if disabled:
                reason = "GPU work is disabled"
            elif not apple:
                reason = "requires native Apple silicon"
            elif not applicable:
                reason = "requires " + ("--feature-type dspsift" if key == "features" else "--pc-fusion-filter fuse")
            elif not os.path.isfile(path) or not os.access(path, os.R_OK if key == "features" else os.X_OK):
                reason = "build the optional component at " + path
            if reason:
                log.ODM_WARNING("Ignoring --metal-%s (%s)" % (key, reason))
            else:
                log.ODM_INFO("Requested experimental Metal %s" % description)
        active = bool(requested and not reason)
        setattr(args, option, True if active else None)
        if not active and hasattr(args, option + "_is_set"):
            delattr(args, option + "_is_set")
        env = "ODM_METAL_" + key.upper()
        if active:
            os.environ[env] = mode
        else:
            os.environ.pop(env, None)


def densifier(args):
    if getattr(args, "metal_depth", False) or getattr(args, "metal_fusion", False):
        return depth_binary()
    return context.omvs_densify_path


def texturer(args):
    return texture_binary() if getattr(args, "metal_texture", False) else context.mvstex_path
