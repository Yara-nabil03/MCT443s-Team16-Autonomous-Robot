"""Camera & black-tape detection test launch on Raspberry Pi 4 (motors stay OFF)."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path


def generate_launch_description():
    spec = spec_from_file_location(
        "autonomous_lane_hw_common", Path(__file__).with_name("hardware_common.py")
    )
    common = module_from_spec(spec)
    spec.loader.exec_module(common)
    return common.make_hardware_launch(0)
