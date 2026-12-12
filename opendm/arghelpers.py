from opendm import log
from shlex import _find_unsafe
import json
import os

def double_quote(s):
    """Return a shell-escaped version of the string *s*."""
    if not s:
        return '""'
    if _find_unsafe(s) is None:
        return s

    # use double quotes, and prefix double quotes with a \
    # the string $"b is then quoted as "$\"b"
    return '"' + s.replace('"', '\\\"') + '"'

def args_to_dict(args):
    args_dict = vars(args)
    result = {}
    for k in sorted(args_dict.keys()):
        # Skip _is_set keys
        if k.endswith("_is_set"):
            continue

        # Don't leak token
        if k == 'sm_cluster' and args_dict[k] is not None:
            result[k] = True
        else:
            result[k] = args_dict[k]
    
    return result

def _saved_options(path):
    if os.path.isfile(path):
        try:
            with open(path, encoding='utf-8') as f:
                saved = json.load(f)
            if isinstance(saved, dict):
                return saved
        except (OSError, ValueError) as e:
            log.ODM_WARNING("Cannot read options from %s: %s" % (path, e))
    return None


def _changes(saved, args, rerun_stages):
    if saved is None:
        return {}
    return {opt: saved.get(opt) for opt, value in args_to_dict(args).items()
            if rerun_stages.get(opt) is not None and value != saved.get(opt)}


def compare_args(opts_json, args, rerun_stages):
    return _changes(_saved_options(opts_json), args, rerun_stages)


def _first_stage(opts_json, args, saved, diff, rerun_stages, processopts):
    if saved is None:
        return None
    stages = [rerun_stages[opt] for opt in diff]
    pending = saved.get('_pending_rerun_from')
    if pending in processopts:
        stages.append(pending)
    if not stages:
        return None

    # Grouped projects perform the downstream work in submodels.
    # A rerun starting after merge would reuse stale split results.
    default_groups = os.path.join(os.path.dirname(opts_json), 'image_groups.txt')
    if ('split_is_set' in args or 'split_image_groups_is_set' in args
            or os.path.isfile(default_groups)):
        return 'dataset'

    # The previous run may have removed undistorted photos and meshes,
    # even if the flag is absent on this invocation.
    if any(stage in ('openmvs', 'odm_filterpoints', 'odm_meshing', 'mvs_texturing') for stage in stages):
        undistorted = os.path.join(os.path.dirname(opts_json), 'opensfm', 'undistorted')
        # A cache-only run can clear the flag without restoring the files.
        incomplete = (os.path.isfile(os.path.join(undistorted, 'nominal_done.txt')) and
                      (not os.path.isdir(os.path.join(undistorted, 'images')) or
                       any(not os.path.isfile(os.path.join(undistorted, item))
                           for item in ('tracks.csv', 'reconstruction.json'))))
        if saved.get('optimize_disk_space') or incomplete:
            stages.append('opensfm')
    return min(stages, key=processopts.index)


def save_opts(opts_json, args):
    from opendm import config
    options = args_to_dict(args)
    # A successful early stop can leave older downstream artifacts in place.
    # Preserve the earliest dirty stage across partial runs and option reversals.
    stop = options.get('rerun') or options.get('end_with')
    if stop and stop != config.processopts[-1]:
        saved = _saved_options(opts_json)
        diff = _changes(saved, args, config.rerun_stages)
        first = _first_stage(opts_json, args, saved, diff, config.rerun_stages, config.processopts)
        if first:
            options['_pending_rerun_from'] = first

    try:
        with open(opts_json, "w", encoding='utf-8') as f:
            json.dump(options, f)
    except Exception as e:
        log.ODM_WARNING("Cannot save options to %s: %s" % (opts_json, str(e)))


def find_rerun_stage(opts_json, args, rerun_stages, processopts):
    if not ('rerun_is_set' in args or 'rerun_from_is_set' in args or 'rerun_all_is_set' in args):
        saved = _saved_options(opts_json)
        diff = _changes(saved, args, rerun_stages)
        first = _first_stage(opts_json, args, saved, diff, rerun_stages, processopts)
        if first:
            return processopts[processopts.index(first):], diff
    return None, {}
