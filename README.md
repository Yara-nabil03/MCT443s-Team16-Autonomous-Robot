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
| Motor controller | ESP32 with motor drivers |
| Camera | Finds the two black lane tapes |
| IMU | Measures the robot's heading |
| Ultrasonic | Detects the boxes in front |
| Wheel encoders | Measure speed and distance |

## How the system works

1. **Sense:** the camera, IMU, ultrasonic and encoders read the surroundings and the robot's motion.
2. **Detect:** the camera picture gives the lane position, and the ultrasonic gives the distance to a box.
3. **Estimate:** the sensor readings are used to estimate the robot's position and heading.
4. **Decide:** the robot keeps its lane, or changes lane when a box is close.
5. **Move:** the controller sends the speed commands to the two motors.

## Project parts

| Part | Description | Where |
|---|---|---|
| ROS 2 and Gazebo | Robot nodes, simulation worlds and launch files | *To be added* |
| Robot hardware | ESP32 motor control and Raspberry Pi connection | *To be added* |
| MATLAB/Simulink | 3D simulation of both tasks with sensor noise and filters (optional bonus part) | [matlab_simulink](matlab_simulink/) |

## How to run

- **ROS 2 and Gazebo:** instructions will be added with the files.
- **MATLAB/Simulink:** see the [MATLAB/Simulink guide](matlab_simulink/README.md).
