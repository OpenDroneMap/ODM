import os
import tempfile
from opendm.ai import get_model
from opendm import log
from opendm.ground import check_candidate
from opendm.system import run


def classify(point_cloud, max_threads=8, expected_ground=None):
    try:
        model = get_model("openpointclass",
            "https://github.com/uav4geo/OpenPointClass/releases/download/v1.1.3/vehicles-vegetation-buildings.zip",
            "v1.0.0",
            name="model.bin")

        if model is None:
            log.ODM_WARNING("OpenPointClass model unavailable. Keeping the ground classification.")
            return False

        with tempfile.TemporaryDirectory(dir=os.path.dirname(os.path.abspath(point_cloud))) as tmp:
            output = os.path.join(tmp, os.path.basename(point_cloud))
            run('pcclassify "%s" "%s" "%s" -u -s 2,64' % (point_cloud, output, model),
                env_vars={'OMP_NUM_THREADS': max_threads})
            if not os.path.isfile(output) or not os.path.getsize(output):
                log.ODM_WARNING("OpenPointClass produced no output. Keeping the ground classification.")
                return False
            check_candidate(point_cloud, output, expected_ground)
            os.replace(output, point_cloud)
            return True
    except Exception as e:
        log.ODM_WARNING("Cannot classify using OpenPointClass: %s. Keeping the ground classification." % e)
        return False

