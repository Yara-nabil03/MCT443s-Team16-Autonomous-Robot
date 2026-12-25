"""Real-hardware Task 2 (Obstacle Avoidance + Lane Switching) launch for Raspberry Pi 4 + ESP32."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path


def generate_launch_description():
    spec = spec_from_file_location(
        "autonomous_lane_hw_common", Path(__file__).with_name("hardware_common.py")
    )
    common = module_from_spec(spec)
    spec.loader.exec_module(common)
    return common.make_hardware_launch(2)
