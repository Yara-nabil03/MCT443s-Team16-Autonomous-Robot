# MCT443s Design of Autonomous Systems — MATLAB & Simulink Simulation (Bonus Part)

This folder contains the complete **MATLAB and Simulink** implementation (Section 5.7 & Section 9.2 of the MCT443s Course Project) matching the ROS 2 Jazzy / Gazebo Harmonic package (`autonomous_lane`) identically.

## 1. Parity with ROS 2 / Gazebo Simulation

Every physical dimension, sensor geometry, update rate, perception algorithm, and controller formula is ported directly from the ROS 2 package:

| Subsystem | ROS 2 / Gazebo Source | MATLAB / Simulink Equivalent |
| :--- | :--- | :--- |
| **Robot Model** (`robotauto_solid`) | `worlds/task1_corrected.sdf` & `task2_steering_test.sdf` (`L = 0.203 m`, `R = 0.034 m`, rear axle `x = -0.059031 m`, initial pose `x = 0.28, y = 0, z = 0.115`) | `config/robot_world_params.m`, `models/diff_drive_step.m`, `models/wheel_and_body_geometry.m` |
| **Lane Camera** (`/lane_camera/image`) | 10 Hz, `240x180` RGB, `hfov = 1.2 rad`, mounted at `(0.11287, -0.0013281, 0.13387)` on `base_link`, clip `[0.03, 10.0]` m | `sensors/render_lane_camera.m` (full pinhole rendering of floor, black tapes, and 3D obstacle boxes) |
| **Lane Vision** (`/road/lane`) | `control/vision.py` (`row = floor(0.85*H) = 153`, dark `< 65`, dark fraction `<= 0.45*W`, run `1..0.1*W`, pair width `0.15*W..0.95*W`, 320-normalized error) | `perception/vision_observe_details.m` (line-for-line port) |
| **Front Ultrasonic Proxy** (`/front_center/scan` -> `/road/front`) | 10 Hz, 9 rays across `[-0.13, +0.13]` rad, `[0.05, 3.0]` m, mounted at `(0.1399, 0.0022119, -0.016293)`; `control/perception.py` (`|angle| <= 0.07` rad min valid range) | `sensors/sim_front_ultrasonic.m`, `perception/perception_front_range.m` |
| **IMU** (`/imu/data`) | 30 Hz `chassis_imu` quaternion -> yaw | `sensors/sim_imu.m` |
| **Wheel Odometry** (`/odom`) | 20 Hz `gz::sim::systems::DiffDrive` | `models/diff_drive_step.m` + 20 Hz sampling in `simulation/simulate_autonomous_car.m` |
| **Task 1 Controller** | `control/task1_race_sprint.py` (10 Hz timer, `RACE_SPEED=0.80`, `ACCEL=0.50`, `TASK1_IMU_GAIN=0.65`, finish stretch at `x >= 8.9`, brake at `x >= 10.15`) | `controllers/task1_controller_init.m`, `controllers/task1_controller_step.m` |
| **Task 2 Controller** | `control/task2_race.py` (20 Hz odom callback, 10 Hz front hits counter, `1.75 m` / 2-hit trigger, `1.15 m` cubic Hermite lane change, `wheel_limit = 0.89 m/s`, finish stretch `x >= 9.0`, brake `x >= 10.0`) | `controllers/task2_controller_init.m`, `controllers/task2_controller_step.m` |
| **Live Sensor Dashboard** | `control/sensor_dashboard.py` | `visualization/init_dashboard.m`, `visualization/update_dashboard.m` (plus live 2D world view) |

## 2. Folder Structure

```text
matlab_simulation/
├── README.md
├── run_task1.m                    # Task 1 entry point (live dashboard + report plots)
├── run_task2.m                    # Task 2 entry point (live dashboard + report plots)
├── run_all_benchmarks.m           # Full benchmark & ablation suite + PNG figure export
├── build_simulink_models.m        # Builds & runs both Simulink (.slx) models
├── config/
│   └── robot_world_params.m       # All robot, sensor, track, obstacle, and controller parameters
├── models/
│   ├── diff_drive_step.m          # Differential-drive rigid-body kinematics & wheel odometry
│   └── wheel_and_body_geometry.m  # Exact chassis/wheel footprints, tape & obstacle clearance
├── sensors/
│   ├── render_lane_camera.m       # Exact 240x180 pinhole RGB camera simulator
│   ├── sim_front_ultrasonic.m     # Exact 9-ray narrow ultrasonic proxy
│   └── sim_imu.m                  # 30 Hz quaternion/yaw IMU model
├── perception/
│   ├── vision_observe_details.m   # Line-for-line port of vision.py
│   └── perception_front_range.m   # Line-for-line port of perception.py
├── controllers/
│   ├── task1_controller_init.m
│   ├── task1_controller_step.m    # Line-for-line port of task1_race_sprint.py
│   ├── task2_controller_init.m
│   └── task2_controller_step.m    # Line-for-line port of task2_race.py
├── simulation/
│   └── simulate_autonomous_car.m  # Unified multi-rate discrete-time engine
├── visualization/
│   ├── init_dashboard.m           # Live camera overlay + telemetry + 2D world animation
│   ├── update_dashboard.m
│   ├── evaluate_run.m             # Section 7 performance evaluation metrics
│   └── plot_results.m             # Technical report plots (trajectory, clearance, telemetry)
└── simulink/                      # Output folder for generated .slx models
```

## 3. Requirements

- **Pure MATLAB simulations** (`run_task1`, `run_task2`, `run_all_benchmarks`): Base MATLAB only (R2020b or newer recommended). **No additional toolboxes are required.**
- **Simulink models** (`build_simulink_models`): MATLAB + Simulink.

## 4. How to Run

Open MATLAB, change directory into `matlab_simulation/`, and run one command at a time:

### Task 1: Lane Following (Fast Run + 1 Summary Figure)
```matlab
res1 = run_task1();                      % Fast (<0.5 s) + 1 clean summary figure
res1 = run_task1('LiveDashboard', true); % Optional: watch live camera + 2D animation
res1_cam = run_task1('ImuGain', 0.0);    % Optional: camera-only baseline
```

### Task 2: Obstacle Avoidance with Lane Switching (Fast Run + 1 Summary Figure)
```matlab
res2 = run_task2();                      % Fast (<0.5 s) + 1 clean summary figure
res2 = run_task2('LiveDashboard', true); % Optional: watch live camera + 2D animation
```

### Run Both Tasks Together (2 Figures Total)
```matlab
results = run_all_benchmarks();          % Prints comparison table + opens 2 figures
results = run_all_benchmarks(true);      % Also saves PNGs into matlab_simulation/results/
```

### Build Simulink Models (`.slx`)
```matlab
build_simulink_models();                 % Builds & saves both .slx files cleanly in simulink/
```
Then open whichever model you want one at a time in Simulink:
```matlab
open_system('simulink/task1_lane_following.slx')
open_system('simulink/task2_obstacle_avoidance.slx')
```
