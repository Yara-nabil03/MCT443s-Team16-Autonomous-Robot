# Autonomous lane project — progress demonstration candidate

Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic. Stop existing Gazebo, bridge, and controllers before starting. This package installs into a separate workspace and does not overwrite ~/Downloads/lane_demo. Original Python scripts are preserved in baseline/; the two corrected SDF worlds and meshes are unchanged.

## Setup (once)

Clone this repository. On Ubuntu, from its main folder:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-rqt-graph ros-jazzy-std-srvs python3-opencv python3-numpy python3-colcon-common-extensions
mkdir -p ~/lane_progress_ws/src
cp -a ros2_ws/src/autonomous_lane ~/lane_progress_ws/src/
cd ~/lane_progress_ws
colcon build --symlink-install
source install/setup.bash
```

## Task 1 / Task 2 (only one at a time)

Terminal 1:
```bash
source /opt/ros/jazzy/setup.bash
source ~/lane_progress_ws/install/setup.bash
export ROS_DOMAIN_ID=43
ros2 launch autonomous_lane task1.launch.py
```

Use `task2.launch.py` for Task 2. Wait for the GUI and dashboard; arrange the windows before starting. Each launch initializes a fresh world at x=0.28, y=0, z=0.115 and creates the controller but holds speed at zero. Terminal 2:
```bash
source /opt/ros/jazzy/setup.bash
source ~/lane_progress_ws/install/setup.bash
export ROS_DOMAIN_ID=43
ros2 service call /start_run std_srvs/srv/Trigger '{}'
```
If it says waiting for sensors, retry once camera and sensor readings are visible. Controller remains alive after finish so the graph is visible; stop the whole launch with Ctrl+C in terminal 1 before launching the other task or repeating. This resets pose and wheel odometry together.

Terminal 3 (optional, live graph and CLI):
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=43
ros2 node list
ros2 topic list -t
ros2 run rqt_graph rqt_graph
```
Use `graph:=true` to start graph automatically instead. For speed benchmark use `gui:=false`; for native Ubuntu use `software_rendering:=0` (Mesa flag off, appropriate GPU drivers required). `dashboard:=false` disables the read-only dashboard. Task 1 `task1_imu_gain:=0.0` restores the previous camera-only normal steering; default 0.65 applies a new capped continuous IMU correction. Task 2 driving algorithm, thresholds and speeds are unchanged. The manual start gate and telemetry are new. Dashboard selected pair is calculated using exactly the same scanline detector as the controllers. Candidate tape marks are orange, selected pair green, lane center red, image center blue, scanline yellow. Pixel error is normalized to 320 pixels. Dashboard uses relative wheel odometry (home x=.28), IMU, ROS velocity commands, and the processed front range. No Gazebo ground-truth pose is queried. The front sensor is a narrow GPU ray approximation of ultrasound, not a physical LiDAR in the hardware project.

## Acceptance test

- Verify both tasks start only after /start_run. Verify live camera pair and error, IMU values and actual steering terms; Task 2 must trigger both lane changes on measured distance. No fixed obstacle positions in controller.
- Inspect live graph, /odom, /imu/data, /cmd_vel, /lane_camera/image; Task 2 additionally /front_center/scan, /road/front, /road/lane. /demo/controller_status contains the actual controller state and correction terms.
- Observe wheels throughout the course in Gazebo, not just final position. No outer tape/obstacle contact; crossing the middle tape is physically necessary during Task 2 lane changes. Confirm instructor interpretation. Odom Y is known to drift on lane changes; do not treat it as ground truth or claim clearance verified from it.
- Record three successful runs per task, both simulated and real durations, finish crossing time and contacts. Previously verified controllers are in baseline/, but this package has not been executed in ROS/Gazebo here. New Task 1 IMU gain and dashboard overhead need testing on Ubuntu. If Task 1 regresses, relaunch with task1_imu_gain:=0.0 and report results. Task 2 odometry fusion not changed pending diagnostic data.
- Native Ubuntu can use `software_rendering:=0`; compare timings with the same settings and display modes. No hard-coded username paths. Course timing uses the reference point crossing x=10, from x=.28 at home; confirm reference with instructor.
