from importlib.util import spec_from_file_location, module_from_spec
from pathlib import Path


def generate_launch_description():
    spec=spec_from_file_location('autonomous_lane_launch_common',Path(__file__).with_name('common.py'))
    common=module_from_spec(spec)
    spec.loader.exec_module(common)
    return common.make_launch(1)
