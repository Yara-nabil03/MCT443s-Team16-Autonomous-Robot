# MCT443s Autonomous Robot – Team 16

Course project for **MCT443s Design of Autonomous Systems**, Faculty of Engineering, Ain Shams University.

We designed, simulated and built a small autonomous robot that drives on a 10 m road, follows its lane with a camera and avoids obstacles without a driver.

## The two tasks

| Task | What the robot does |
|---|---|
| **Task 1 – Lane following** | Drives along a 10 m road and stays in the middle of a 40 cm lane marked with black tape |
| **Task 2 – Obstacle avoidance** | Drives on a two-lane road, detects a box in the right lane (4 m) and a box in the left lane (8 m), and changes lane each time |

## The robot

| Part | What we use |
|---|---|
| Drive | Differential drive with two DC motors |
| Main computer | Raspberry Pi 4 (Ubuntu 24.04, ROS 2 Jazzy) |
| Motor controller | ESP32 with a Hiwonder motor driver |
| Pi Camera (5 MP, Rev 1.3) | Finds the two black lane tapes |
| IMU (MPU-6050) | Measures the robot's heading |
| Ultrasonic (HC-SR04) | Detects the boxes in front |
| Wheel encoders | Measure speed and distance |

## How the system works

1. **Sense:** the camera, IMU, ultrasonic and encoders read the surroundings and the robot's motion.
2. **Detect:** the camera picture gives the lane position, and the ultrasonic gives the distance to a box.
3. **Estimate:** the sensor readings are used to estimate the robot's position and heading.
4. **Decide:** the robot keeps its lane, or changes lane when a box is close.
5. **Move:** the controller sends the speed commands to the two motors.

## Project parts

| Folder | What is inside |
|---|---|
| [ros2_ws/src/autonomous_lane](ros2_ws/src/autonomous_lane/) | ROS 2 package: lane detection, Task 1 and Task 2 controllers, ESP32 bridge, dashboard, Gazebo worlds and launch files |
| [robot_description](robot_description/robotauto_solid/) | Robot model exported from SolidWorks (URDF and 3D shapes) |
| [hardware](hardware/esp32_low_level/) | ESP32 program for the motors, encoders, IMU and ultrasonic, and a Bluetooth dashboard |
| [matlab_simulation](matlab_simulation/) | MATLAB model and Simulink models of Task 1 and Task 2, copied from the ROS 2 algorithms (bonus part) |
| [robotauto_solid](robotauto_solid/) | Simscape Multibody 3D model with sensor noise, EKF and filters (bonus part) |
| [docs](docs/) | Hardware guide and SolidWorks to ROS 2 guide |

### ROS 2 nodes and topics

| Program | Job | Main topics |
|---|---|---|
| `pi_camera_node.py` | Sends the camera picture (real robot) | `/lane_camera/image` |
| `perception.py` | Finds the lane, using the lane detector in `vision.py`, and the distance to a box (Task 2; Task 1 reads the camera directly) | `/road/lane`, `/road/front` |
| `task1_race_sprint.py`, `task2_race.py` | Control the robot in Task 1 and Task 2 | `/cmd_vel` |
| `esp32_bridge.py` | Connects ROS 2 to the ESP32 (real robot) | `/odom`, `/imu/data`, `/front_center/scan` |
| `sensor_dashboard.py` | Shows the camera and sensor values live | reads the topics above |

In the simulation, Gazebo replaces the camera node and the ESP32 bridge.

## Simulation models

| Model | What it is used for |
|---|---|
| Gazebo + ROS 2 | Runs the same control programs as the real robot |
| MATLAB / Simulink | Fast tests of the lane detector and the controllers |
| Simscape Multibody | 3D physics with noisy sensors and filters |

## Results

| Run | Task 1 | Task 2 |
|---|---:|---:|
| Gazebo + ROS 2 | 13.4 s | 16.4 s |
| MATLAB / Simulink | 13.3 s | 16.6 s |
| Real robot (competition run, timed by hand) | about 15 s | about 25 s |

The real robot completed both tasks, passed both boxes and did not touch the outer tape. The Simscape results are in its [own README](robotauto_solid/README.md).

## How to run

### 1. Gazebo simulation (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic)

Install the needed packages once:

```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-rqt-graph ros-jazzy-std-srvs python3-opencv python3-numpy python3-colcon-common-extensions
```

Build and start a task:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=43
ros2 launch autonomous_lane task1.launch.py   # or task2.launch.py
```

The robot waits for a start command. Send it from a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=43
ros2 service call /start_run std_srvs/srv/Trigger '{}'
```

More options are in the [ROS 2 package README](ros2_ws/src/autonomous_lane/README.md).

### 2. Real robot (Raspberry Pi 4 and ESP32)

Follow the [hardware guide](docs/HARDWARE_GUIDE.md). It covers uploading the ESP32 program, setting up the Raspberry Pi, checking the camera and running both tasks.

### 3. MATLAB/Simulink

In MATLAB, open the `matlab_simulation` folder and type:

```matlab
run_task1();
run_task2();
```

More options and the Simulink models are in the [MATLAB/Simulink guide](matlab_simulation/README.md).

### 4. Simscape Multibody (3D)

Follow the [Simscape guide](robotauto_solid/README.md).

## Notes

- `robot_description` is the original SolidWorks export, so its launch files are for ROS 1. The [SolidWorks to ROS 2 guide](docs/SolidWorks_to_ROS2_Guide.md) (in Arabic) explains how to convert such a package.
