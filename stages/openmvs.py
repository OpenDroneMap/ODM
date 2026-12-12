import shutil, os, glob, math, tempfile

from opendm import log
from opendm import io
from opendm import system
from opendm import metal
from opendm import types
from opendm.gpu import has_gpu
from opendm.utils import get_depthmap_resolution
from opendm.osfm import OSFMContext
from opendm.point_cloud import fast_merge_ply


# A normalized SIGTERM (143) is cancellation, not a reason to restart.
_MEMORY_FAILURES = (137, 3221226505)
_PLY_BYTES = {
    "char": 1, "int8": 1, "uchar": 1, "uint8": 1,
    "short": 2, "int16": 2, "ushort": 2, "uint16": 2,
    "int": 4, "int32": 4, "uint": 4, "uint32": 4, "float": 4, "float32": 4,
    "double": 8, "float64": 8,
}


def _cloud_layout(path):
    """Check the fixed-width binary point format OpenMVS writes, without loading the cloud."""
    try:
        with open(path, "rb") as stream:
            if stream.readline(128).strip() != b"ply":
                raise ValueError("missing PLY signature")
            encoding = stream.readline(128).strip()
            if encoding not in (b"format binary_little_endian 1.0", b"format binary_big_endian 1.0"):
                raise ValueError("expected a binary PLY")
            count = None
            properties = []
            for _ in range(98):
                fields = stream.readline(4096).decode("ascii").split()
                if fields == ["end_header"]:
                    break
                if fields and fields[0] in ("comment", "obj_info"):
                    continue
                if len(fields) == 3 and fields[:2] == ["element", "vertex"] and count is None:
                    count = int(fields[2])
                elif len(fields) == 3 and fields[0] == "property" and count is not None:
                    properties.append((fields[1], fields[2]))
                else:
                    raise ValueError("invalid point cloud header")
            else:
                raise ValueError("missing end_header")
            if not count or count < 0 or not {"x", "y", "z"}.issubset(name for _, name in properties):
                raise ValueError("expected vertices with XYZ coordinates")
            stride = sum(_PLY_BYTES[dtype] for dtype, _ in properties)
            if count * stride != os.fstat(stream.fileno()).st_size - stream.tell():
                raise ValueError("point data size does not match header")
            return count, (encoding, tuple(properties))
    except (OSError, ValueError, KeyError) as e:
        raise system.ExitException("Missing or incomplete OpenMVS cloud %s (%s)" % (path, e)) from e


def _run_cloud_tool(command, output):
    """Never reuse the output of a failed tool as a complete tile on resume."""
    if os.path.isfile(output):
        os.remove(output)
    complete = False
    try:
        system.run(command)
        _cloud_layout(output)
        complete = True
    finally:
        if not complete and os.path.isfile(output):
            os.remove(output)


def _publish_tiles(paths, output):
    # fast_merge_ply concatenates payloads. Verify all layouts and lengths
    # first, then publish only after the merged count has also been checked.
    layouts = [_cloud_layout(path) for path in paths]
    if len({layout for _, layout in layouts}) != 1:
        raise system.ExitException("OpenMVS tiles have incompatible or missing point data")
    if len(paths) == 1:
        os.replace(paths[0], output)
        return
    with tempfile.TemporaryDirectory(dir=os.path.dirname(output), prefix="merge-") as tmp:
        staged = os.path.join(tmp, "merged.ply")
        fast_merge_ply(paths, staged)
        if _cloud_layout(staged) != (sum(n for n, _ in layouts), layouts[0][1]):
            raise system.ExitException("OpenMVS merge produced an incomplete point cloud")
        os.replace(staged, output)


class ODMOpenMVSStage(types.ODM_Stage):
    def process(self, args, outputs):
        # get inputs
        tree = outputs['tree']
        reconstruction = outputs['reconstruction']
        photos = reconstruction.photos
        octx = OSFMContext(tree.opensfm)
        pc_tile = False
        densify_path = metal.densifier(args)

        if not photos:
            raise system.ExitException('Not enough photos in photos array to start OpenMVS')

        # check if reconstruction was done before
        if not io.file_exists(tree.openmvs_model) or self.rerun():
            if self.rerun():
                if io.dir_exists(tree.openmvs):
                    shutil.rmtree(tree.openmvs)

            # export reconstruction from opensfm
            openmvs_scene_file = os.path.join(tree.openmvs, "scene.mvs")
            if not io.file_exists(openmvs_scene_file) or self.rerun():
                cmd = 'export_openmvs'
                octx.run(cmd)
            else:
                log.ODM_WARNING("Found existing %s" % openmvs_scene_file)
            
            self.update_progress(10)

            depthmaps_dir = os.path.join(tree.openmvs, "depthmaps")

            if io.dir_exists(depthmaps_dir) and self.rerun():
                shutil.rmtree(depthmaps_dir)

            if not io.dir_exists(depthmaps_dir):
                os.mkdir(depthmaps_dir)

            depthmap_resolution = get_depthmap_resolution(args, photos)
            log.ODM_INFO("Depthmap resolution set to: %spx" % depthmap_resolution)

            if outputs["undist_image_max_size"] <= depthmap_resolution:
                resolution_level = 0
            else:
                resolution_level = int(round(math.log(outputs['undist_image_max_size'] / float(depthmap_resolution)) / math.log(2)))

            log.ODM_INFO("Running dense reconstruction. This might take a while.")
            
            log.ODM_INFO("Estimating depthmaps")
            number_views_fuse = 2
            fusion_filter = {'merge': 0, 'fuse': 1, 'dense-fuse': 2}[args.pc_fusion_filter]
            densify_ini_file = os.path.join(tree.openmvs, 'Densify.ini')
            subres_levels = 2 # The number of lower resolutions to process before estimating output resolution depthmap.
            filter_point_th = -20
            min_resolution = 320 if args.pc_quality in ["low", "lowest"] else 640

            config = [
                "--resolution-level %s" % int(resolution_level),
                '--dense-config-file "%s"' % densify_ini_file,
                "--max-resolution %s" % int(outputs['undist_image_max_size']),
                "--min-resolution %s" % min_resolution,
                "--number-views-fuse %s" % number_views_fuse,
                "--fusion-filter %s" % fusion_filter,
                "--fusion-depth-diff-threshold %s" % args.pc_fusion_depth_diff,
                "--fusion-reprojection-threshold %s" % args.pc_fusion_reprojection,
                "--sub-resolution-levels %s" % subres_levels,
                "--postprocess-dmaps 7", # 2.4.0 default changed to 0
                "--archive-type 3",
                '-w "%s"' % depthmaps_dir, 
                "-v 0"
            ]

            gpu_config = []
            use_gpu = has_gpu(args)
            if use_gpu:
                gpu_config.append("--cuda-device -1")
            else:
                gpu_config.append("--cuda-device -2")

            # DensifyPointCloud estimates the ROI and runs tower detection on
            # every invocation, so these go to the split, fuse and filter calls too.
            # tower-mode 4, the 2.4.0 default, appends synthetic tower points to the cloud.
            extra_config = [
                "--max-threads %s" % args.max_concurrency,
                "--tower-mode 3",
                "--up-axis 2",
            ]

            if args.pc_skip_geometric:
                extra_config.append("--geometric-iters 0")

            if not args.pc_crop_to_roi:
                extra_config.append("--crop-to-roi 0")

            masks_dir = os.path.join(tree.opensfm, "undistorted", "masks")
            masks = os.path.exists(masks_dir) and len(os.listdir(masks_dir)) > 0
            if masks:
                extra_config.append("--ignore-mask-label 0")

            with open(densify_ini_file, 'w+') as f:
                f.write("Optimize = 7\nMin Views Filter = 1\n")

            def run_densify():
                system.run('"%s" "%s" %s' % (densify_path,
                                        openmvs_scene_file,
                                        ' '.join(config + gpu_config + extra_config)))
            
            try:
                run_densify()
            except system.SubprocessException as e:
                # If the GPU was enabled and the program failed,
                # try to run it again without GPU
                if e.errorCode == 1 and use_gpu:
                    log.ODM_WARNING("OpenMVS failed with GPU, is your graphics card driver up to date? Falling back to CPU.")
                    gpu_config = ["--cuda-device -2"]
                    run_densify()
                elif e.errorCode in _MEMORY_FAILURES:
                    log.ODM_WARNING("OpenMVS ran out of memory, we're going to turn on tiling to see if we can process this.")
                    pc_tile = True
                    config.append("--fusion-mode 1")
                    run_densify()
                else:
                    raise

            self.update_progress(85)
            files_to_remove = []
            scene_dense = os.path.join(tree.openmvs, 'scene_dense.mvs')

            if pc_tile:
                log.ODM_INFO("Computing sub-scenes")

                subscene_densify_ini_file = os.path.join(tree.openmvs, 'subscene-config.ini')
                with open(subscene_densify_ini_file, 'w+') as f:
                    f.write("Optimize = 0\nEstimation Geometric Iters = 0\nMin Views Filter = 1\n")

                config = [
                    "--sub-scene-area 660000", # 8000
                    '-w "%s"' % depthmaps_dir, 
                    "-v 0",
                ]
                system.run('"%s" "%s" %s' % (densify_path,
                                        openmvs_scene_file,
                                        ' '.join(config + gpu_config + extra_config)))
                
                scene_files = sorted(glob.glob(os.path.join(tree.openmvs, "scene_[0-9][0-9][0-9][0-9].mvs")))
                if len(scene_files) == 0:
                    raise system.ExitException("No OpenMVS scenes found. This could be a bug, or the reconstruction could not be processed.")

                log.ODM_INFO("Fusing depthmaps for %s scenes" % len(scene_files))
                
                scene_ply_files = []

                for sf in scene_files:
                    p, _ = os.path.splitext(sf)
                    scene_ply_unfiltered = p + "_dense.ply"
                    scene_ply = p + "_dense_dense_filtered.ply"
                    scene_dense_mvs = p + "_dense.mvs"

                    files_to_remove += [scene_ply, sf, scene_dense_mvs, scene_ply_unfiltered]
                    scene_ply_files.append(scene_ply)

                    if not io.file_exists(scene_ply) or self.rerun():
                        # Fuse
                        config = [
                            '--resolution-level %s' % int(resolution_level),
                            '--max-resolution %s' % int(outputs['undist_image_max_size']),
                            "--sub-resolution-levels %s" % subres_levels,
                            '--dense-config-file "%s"' % subscene_densify_ini_file,
                            '--number-views-fuse %s' % number_views_fuse,
                            '--fusion-filter %s' % fusion_filter,
                            '--fusion-depth-diff-threshold %s' % args.pc_fusion_depth_diff,
                            '--fusion-reprojection-threshold %s' % args.pc_fusion_reprojection,
                            '--archive-type 3',
                            '--postprocess-dmaps 0',
                            '-w "%s"' % depthmaps_dir,
                            '-v 0',
                        ]
                        if not args.pc_skip_geometric:
                            config.append('--geometric-iters 0')

                        _run_cloud_tool('"%s" "%s" %s' % (
                            densify_path, sf, ' '.join(config + gpu_config + extra_config)), scene_ply_unfiltered)
                        if args.pc_filter > 0:
                            _run_cloud_tool('"%s" "%s" --filter-point-cloud %s -v 0 --archive-type 3 %s' % (
                                densify_path, scene_dense_mvs, filter_point_th,
                                ' '.join(gpu_config + extra_config)), scene_ply)
                        else:
                            log.ODM_INFO("Skipped filtering, %s --> %s" % (scene_ply_unfiltered, scene_ply))
                            os.replace(scene_ply_unfiltered, scene_ply)
                    else:
                        log.ODM_WARNING("Found existing dense scene file %s" % scene_ply)

                # Merge
                log.ODM_INFO("Merging %s scene files" % len(scene_ply_files))
                _publish_tiles(scene_ply_files, tree.openmvs_model)
            else:
                def skip_filtering():
                    # Just rename
                    scene_dense_ply = os.path.join(tree.openmvs, 'scene_dense.ply')
                    if not os.path.exists(scene_dense_ply):
                        raise system.ExitException("Dense reconstruction failed. This could be due to poor georeferencing or insufficient image overlap.")

                    _cloud_layout(scene_dense_ply)
                    log.ODM_INFO("Skipped filtering, %s --> %s" % (scene_dense_ply, tree.openmvs_model))
                    os.replace(scene_dense_ply, tree.openmvs_model)

                # Filter all at once
                if args.pc_filter > 0:
                    if os.path.exists(scene_dense):
                        config = [
                            "--filter-point-cloud %s" % filter_point_th,
                            '-i "%s"' % scene_dense,
                            "-v 0"
                        ]
                        try:
                            _run_cloud_tool('"%s" %s' % (
                                densify_path, ' '.join(config + gpu_config + extra_config)), tree.openmvs_model)
                        except system.SubprocessException as e:
                            if e.errorCode in _MEMORY_FAILURES:
                                log.ODM_WARNING("OpenMVS filtering ran out of memory, visibility checks will be skipped.")
                                skip_filtering()
                            else:
                                raise
                    else:
                        raise system.ExitException("Cannot find scene_dense.mvs, dense reconstruction probably failed. Exiting...")
                else:
                    skip_filtering()

            self.update_progress(95)

            if args.optimize_disk_space:
                files = [scene_dense,
                         os.path.join(tree.openmvs, 'scene_dense.ply'),
                         os.path.join(tree.openmvs, 'scene_dense_dense_filtered.mvs'),
                         octx.path("undistorted", "tracks.csv"),
                         octx.path("undistorted", "reconstruction.json")
                        ] + files_to_remove
                for f in files:
                    if os.path.exists(f):
                        os.remove(f)
                shutil.rmtree(depthmaps_dir)
        else:
            log.ODM_WARNING('Found a valid OpenMVS reconstruction file in: %s' %
                            tree.openmvs_model)
