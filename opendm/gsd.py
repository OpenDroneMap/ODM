import os
import json
import numpy as np
import math
from functools import lru_cache
from opendm import log
from opendm.shots import get_origin, has_gps_accuracy
from scipy import spatial

def rounded_gsd(reconstruction_json, default_value=None, ndigits=0, ignore_gsd=False):
    """
    :param reconstruction_json path to OpenSfM's reconstruction.json
    :return GSD value rounded. If GSD cannot be computed, or ignore_gsd is set, it returns a default value.
    """
    if ignore_gsd:
        return default_value

    gsd = opensfm_reconstruction_average_gsd(reconstruction_json)

    if gsd is not None:
        return round(gsd, ndigits)
    else:
        return default_value


def image_max_size(photos, target_resolution, reconstruction_json, gsd_error_estimate = 0.5, ignore_gsd=False, has_gcp=False):
    """
    :param photos images database
    :param target_resolution resolution the user wants have in cm / pixel
    :param reconstruction_json path to OpenSfM's reconstruction.json
    :param gsd_error_estimate percentage of estimated error in the GSD calculation to set an upper bound on resolution.
    :param ignore_gsd if set to True, simply return the largest side of the largest image in the images database.
    :return A dimension in pixels calculated by taking the image_scale_factor and applying it to the size of the largest image.
        Returned value is never higher than the size of the largest side of the largest image.
    """
    max_width = 0
    max_height = 0
    if ignore_gsd:
        isf = 1.0
    else:
        isf = image_scale_factor(target_resolution, reconstruction_json, gsd_error_estimate, has_gcp=has_gcp)

    for p in photos:
        max_width = max(p.width, max_width)
        max_height = max(p.height, max_height)

    return int(math.ceil(max(max_width, max_height) * isf))

def image_scale_factor(target_resolution, reconstruction_json, gsd_error_estimate = 0.5, has_gcp=False):
    """
    :param target_resolution resolution the user wants have in cm / pixel
    :param reconstruction_json path to OpenSfM's reconstruction.json
    :param gsd_error_estimate percentage of estimated error in the GSD calculation to set an upper bound on resolution.
    :return A down-scale (<= 1) value to apply to images to achieve the target resolution by comparing the current GSD of the reconstruction.
        If a GSD cannot be computed, it just returns 1. Returned scale values are never higher than 1 and are always obtained by dividing by 2 (e.g. 0.5, 0.25, etc.)
    """
    gsd = opensfm_reconstruction_average_gsd(reconstruction_json, use_all_shots=has_gcp)

    if gsd is None or target_resolution <= 0:
        return 1.0
    isf = abs(gsd * (1 + gsd_error_estimate)) / target_resolution
    if not isf:
        return 1.0
    scale = 1.0
    while scale / 2 >= isf:
        scale /= 2
    return scale


def cap_resolution(resolution, reconstruction_json, gsd_error_estimate = 0.1, gsd_scaling = 1.0, ignore_gsd=False,
                   ignore_resolution=False, has_gcp=False):
    """
    :param resolution resolution in cm / pixel
    :param reconstruction_json path to OpenSfM's reconstruction.json
    :param gsd_error_estimate percentage of estimated error in the GSD calculation to set an upper bound on resolution.
    :param gsd_scaling scaling of estimated GSD.
    :param ignore_gsd when set to True, forces the function to just return resolution.
    :param ignore_resolution when set to True, forces the function to return a value based on GSD.
    :return The max value between resolution and the GSD computed from the reconstruction.
        If a GSD cannot be computed, or ignore_gsd is set to True, it just returns resolution. Units are in cm / pixel.
    """
    if ignore_gsd:
        return resolution

    gsd = opensfm_reconstruction_average_gsd(reconstruction_json, use_all_shots=has_gcp or ignore_resolution)

    if gsd is not None:
        gsd = gsd * (1 - gsd_error_estimate) * gsd_scaling
        if gsd > resolution or ignore_resolution:
            log.ODM_WARNING('Maximum resolution set to {} * (GSD - {}%) '
                            '({:.2f} cm / pixel, requested resolution was {:.2f} cm / pixel)'
                            .format(gsd_scaling, gsd_error_estimate * 100, gsd, resolution))
            return gsd
        else:
            return resolution
    else:
        log.ODM_WARNING('Cannot calculate GSD, using requested resolution of {:.2f}'.format(resolution))
        return resolution


@lru_cache(maxsize=None)
def opensfm_reconstruction_average_gsd(reconstruction_json, use_all_shots=False):
    """
    Computes the average Ground Sampling Distance of an OpenSfM reconstruction.
    :param reconstruction_json path to OpenSfM's reconstruction.json
    :return Ground sampling distance in cm/pixel, or None if unknown.
    """
    if not os.path.isfile(reconstruction_json):
        raise IOError("%s does not exist." % reconstruction_json)

    with open(reconstruction_json) as f:
        data = json.load(f)

    if not data or not data[0].get('points'):
        return None

    reconstruction = data[0]
    points = np.array([p['coordinates'] for p in reconstruction['points'].values()])
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        return None
    tree = spatial.cKDTree(points[:, :2])

    gsds = []
    for shot in reconstruction['shots'].values():
        if not use_all_shots and not has_gps_accuracy(shot):
            continue

        camera = reconstruction['cameras'][shot['camera']]
        focal_ratio = camera.get('focal', camera.get('focal_x'))
        if not focal_ratio or not camera.get('width'):
            log.ODM_WARNING("Missing focal length or image width in %s" % reconstruction_json)
            continue

        origin = get_origin(shot)
        if not np.isfinite(origin).all():
            continue
        # A query for more points than exist returns out-of-range indices.
        _, neighbors = tree.query(origin[:2], k=min(9, len(points)))
        height = origin[2] - np.median(points[neighbors, 2])
        value = calculate_gsd_from_focal_ratio(focal_ratio, height, camera['width'])
        if value and np.isfinite(value):
            gsds.append(value)

    if not gsds:
        return None
    mean = float(np.mean(gsds))
    if mean < 0:
        log.ODM_WARNING("Negative GSD estimated, this might indicate a flipped Z-axis.")
    return abs(mean) if mean else None

def calculate_gsd(sensor_width, flight_height, focal_length, image_width):
    """
    :param sensor_width in millimeters
    :param flight_height in meters
    :param focal_length in millimeters
    :param image_width in pixels
    :return Ground Sampling Distance

    >>> round(calculate_gsd(13.2, 100, 8.8, 5472), 2)
    2.74
    >>> calculate_gsd(13.2, 100, 0, 2000)
    >>> calculate_gsd(13.2, 100, 8.8, 0)
    """
    if sensor_width != 0 and focal_length != 0:
        return calculate_gsd_from_focal_ratio(focal_length / sensor_width, 
                                                flight_height, 
                                                image_width)
    else:
        return None


def calculate_gsd_from_focal_ratio(focal_ratio, flight_height, image_width):
    """
    :param focal_ratio focal length (mm) / sensor_width (mm)
    :param flight_height in meters
    :param image_width in pixels
    :return Ground Sampling Distance
    """
    if focal_ratio == 0 or image_width == 0:
        return None
    
    return ((flight_height * 100) / image_width) / focal_ratio
