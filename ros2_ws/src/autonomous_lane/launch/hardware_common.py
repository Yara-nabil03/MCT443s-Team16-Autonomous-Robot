"""Shared Raspberry Pi 4 hardware launch setup (no Gazebo/GUI on the Pi).

Supports:
  task = 0 : Camera + perception calibration check ONLY (motors stay off)
  task = 1 : Task 1 (10 m single-lane camera + IMU lane following)
  task = 2 : Task 2 (10 m two-lane camera + IMU + ultrasonic obstacle avoidance)
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration


def make_hardware_launch(task: int) -> LaunchDescription:
    root = Path(get_package_share_directory("autonomous_lane"))
    control = root / "control"

    def process(cmd, **kwargs):
        return ExecuteProcess(cmd=cmd, output="screen", **kwargs)

    def script(name, *args, **kwargs):
        return process(["python3", "-u", str(control / name), *args], **kwargs)

    actions = [
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyUSB0",
            description="ESP32 USB serial device (/dev/ttyUSB0 or /dev/ttyACM0)",
        ),
        DeclareLaunchArgument(
            "race_speed",
            default_value="0.45",
            description="Target cruise speed [m/s] (hardware wheel cap is 0.68 m/s)",
        ),
        DeclareLaunchArgument(
            "switch_speed",
            default_value="0.32",
            description="Task 2 lane-change speed [m/s]",
        ),
        DeclareLaunchArgument(
            "trigger_max",
            default_value="1.35",
            description="Task 2 ultrasonic obstacle trigger max distance [m]",
        ),
        DeclareLaunchArgument(
            "task1_imu_gain",
            default_value="0.65",
            description="IMU heading stabilization gain for Task 1",
        ),
        DeclareLaunchArgument(
            "adaptive_tape",
            default_value="1",
            description="1 = adaptive contrast black-tape detection for real floor lighting",
        ),
        DeclareLaunchArgument(
            "dark_thresh",
            default_value="85",
            description="Base black-tape brightness threshold (0..255)",
        ),
        DeclareLaunchArgument(
            "dark_drop",
            default_value="38",
            description="Adaptive contrast drop below floor brightness (0..255)",
        ),
        DeclareLaunchArgument(
            "scanline_frac",
            default_value="0.85",
            description="Vertical scanline fraction (0.0 top .. 1.0 bottom)",
        ),
        DeclareLaunchArgument(
            "camera_flip",
            default_value="0",
            description="Set 1 if the Pi Camera is mounted upside down (180 deg)",
        ),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "43"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        SetEnvironmentVariable("ESP32_PORT", LaunchConfiguration("serial_port")),
        # Task 1 hardware speeds
        SetEnvironmentVariable("RACE_SPEED", LaunchConfiguration("race_speed")),
        SetEnvironmentVariable("RACE_ACCEL", "0.40"),
        SetEnvironmentVariable("LAUNCH_ACCEL", "0.40"),
        SetEnvironmentVariable("TASK1_IMU_GAIN", LaunchConfiguration("task1_imu_gain")),
        # Task 2 hardware speeds & wheel safety cap (physical cap = 0.68 m/s)
        SetEnvironmentVariable("TASK2_CRUISE_SPEED", LaunchConfiguration("race_speed")),
        SetEnvironmentVariable("TASK2_SWITCH_SPEED", LaunchConfiguration("switch_speed")),
        SetEnvironmentVariable("TASK2_FINISH_SPEED", LaunchConfiguration("race_speed")),
        SetEnvironmentVariable("TASK2_WHEEL_LIMIT", "0.64"),
        SetEnvironmentVariable("TASK2_TRIGGER_MAX", LaunchConfiguration("trigger_max")),
        SetEnvironmentVariable("TASK2_EMERGENCY_DIST", "0.24"),
        SetEnvironmentVariable("TASK2_ACCEL", "0.40"),
        SetEnvironmentVariable("TASK2_DECEL", "0.90"),
        # Real Pi Camera black-tape detection parameters
        SetEnvironmentVariable("ADAPTIVE_TAPE", LaunchConfiguration("adaptive_tape")),
        SetEnvironmentVariable("DARK_THRESH", LaunchConfiguration("dark_thresh")),
        SetEnvironmentVariable("DARK_DROP", LaunchConfiguration("dark_drop")),
        SetEnvironmentVariable("SCANLINE_FRAC", LaunchConfiguration("scanline_frac")),
        SetEnvironmentVariable("CAMERA_FLIP", LaunchConfiguration("camera_flip")),
        # 1. Raspberry Pi Camera Module (5MP Rev 1.3 OV5647) via direct V4L2 pGAA node
        script("pi_camera_node.py"),
    ]

    if task == 0:
        # Camera + perception calibration check only (motors stay completely off)
        actions.append(script("perception.py"))
        return LaunchDescription(actions)

    # 2. ESP32 USB serial hardware bridge (/cmd_vel <-> /odom, /imu/data, /front_center/scan)
    actions.append(script("esp32_bridge.py"))

    if task == 2:
        actions.append(script("perception.py"))

    actions.append(
        script("task1_race_sprint.py" if task == 1 else "task2_race.py")
    )

    return LaunchDescription(actions)
