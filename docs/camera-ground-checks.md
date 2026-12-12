# Checking camera headings and ground classification

Run these checks from the ODM checkout in its installed environment. Both
commands print summary statistics and leave the project unchanged.

## Camera orientation

```sh
pixi run --locked python scripts/check_camera_headings.py /path/to/project
```

Use one georeferenced flight with consistent orientation metadata. The check
loads original images from `images/` and solved world-to-camera rotations
from `opensfm/reconstruction.topocentric.json`. It groups results by connected
component and camera, skipping missing files and unusable or rotated EXIF
orientations. It reads fresh image angles, ignoring prior CLI corrections and
`geo.txt` angle overrides.

For DJI gimbal tags, ODM prefers camera heading over aircraft heading.
It applies the mount rotation after the gimbal rotations so roll preserves
the viewing direction. Reported pitch still uses zero for nadir. To refresh
existing cached metadata after upgrading, run ODM with `--rerun-from dataset`.

* `original` gives the 3D rotation disagreement in degrees, including tilt.
* `vertical` measures disagreement in the direction of local up in camera
  coordinates. A yaw correction cannot remove this component.
* `offset_clockwise_deg` estimates one common heading correction. The script
  fits a rotation about local up for each usable pose, unwraps the angles
  about their circular mean and takes the median. The sign is positive
  clockwise. `offset_spread` describes absolute deviations from that median.
* `in_sample` gives the 3D disagreement after the fitted correction. For
  at least four usable poses, `holdout` tests an estimate from the first
  half on the remaining images in capture-time order when available.

All poses come from the same joint reconstruction, which may itself have
orientation errors or depend on the metadata. Use independent control
before accepting a calibration. Mixed flights or varied magnetic conditions
can produce different biases even with the same camera.

Use `--camera-yaw-offset` only for a validated constant offset across the
project. Values range from −180 to +180 degrees. A value of zero or omission
leaves headings unchanged. Explicit angles in `geo.txt` take precedence.
Changing or removing the offset normally restarts at the dataset stage.
If a manual rerun would reuse conflicting metadata, use `--rerun-from dataset`
with all desired options.

## Ground labels

```sh
pixi run --locked python scripts/check_ground.py \
  /path/to/project/odm_georeferencing/odm_georeferenced_model.laz \
  --cells 1 0.5 0.25 --thresholds 0.5 0.25
```

Use a local or projected cloud in metres. For a cloud without a CRS, check
units yourself. Sampling takes every Nth point in file order, targeting at
most two million points. This can reflect scan order. `--step 1` uses all
points and can require substantial memory. Every trial resets the sample's
labels and uses the same points. The input labels were typically computed
on a denser cloud, so the same settings can give different labels.

* `--cells` changes the Simple Morphological Filter (SMRF) cell size in
  metres. `--thresholds` varies its elevation threshold. Neither changes
  output DEM pixel size.
* Ground is LAS class 2. `gained_vs_input` and `lost_vs_input` compare
  ground masks. `was_building` counts input class 6 points now called ground.
  These input classes are predictions.
* `cells_at_least_10` counts evaluation cells with at least ten ground points.
  `height_span_p50_m` and `height_span_p95_m` summarize the within-cell
  90th minus 10th percentile elevation, using lower order statistics.
  The default evaluation cell is 0.5 m across, independent of SMRF cell size.

Inspect terrain coverage and height spread together. Steps, slopes and snow
can increase spread, and a restrictive threshold can remove genuine terrain.
Validate against known surfaces or independently surveyed heights before
setting `--smrf-cell` or `--smrf-threshold`. Snow can conceal the actual ground.

## Output checks and restart behavior

`--dtm` and `--pc-rectify` enable classification. ODM checks temporary results
before replacing the source cloud. These checks cover point count, readable
class labels, dimensions, CRS, bounds and embedded ODM records such as ground
control data. An empty ground class produces a warning. The optional
OpenPointClass step must preserve the ordered SMRF ground mask. Its failure
leaves the SMRF result available. Optional rectification may add points and
change ground labels.

`odm_georeferencing/pc_classify_done.txt` records SMRF settings, counts and
OpenPointClass status. A missing, stale or incompatible marker triggers a
retry. A failed optional rectification can be retried without repeating
SMRF. A valid marker from an earlier build can lack the new counters.
Use `--rerun-from odm_georeferencing` for a fresh classification of a regular
project, for example after installing a previously unavailable model.
