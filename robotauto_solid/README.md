# Simscape Multibody simulation

This is the 3D simulation in the optional MATLAB/Simulink part of the project (Section 5.7 of the project description). It simulates our differential-drive robot in both tasks, with sensor noise and filters. For the whole project, see the [main README](../README.md).

| Task 1 – Lane following | Task 2 – Obstacle avoidance |
|---|---|
| ![Task 1 result](docs/task1.png) | ![Task 2 result](docs/task2.png) |

## What you need

- MATLAB **R2024a** or newer
- Simulink, Simscape and Simscape Multibody (only for the 3D model)

## How to run

### 3D model (Simulink)

1. Open `matlab/ra_params.m` and choose the task: `c.task = 1` or `c.task = 2`. Save the file.
2. Open `robotauto_sim2.slx`.
3. Press **Run**. The 3D animation opens in Mechanics Explorer.
4. To see the result graphs and check the lane, type in the MATLAB Command Window:

```matlab
T = ra_simscape_log(out);
ra_plot_noise(T, c)
ra_check_lane(T.t, [T.X T.Y T.theta], p, c);
```

### Quick simulation (MATLAB only)

In MATLAB, go to the `robotauto_solid` folder and type:

```matlab
addpath('matlab')
ra_sim(1)          % Task 1, with noise and filters
ra_sim(2)          % Task 2, with noise and filters
ra_sim(2, 1, 0)    % Task 2, with noise but without filters
```

## How it works

| Block in the model | Job |
|---|---|
| Mission Controller & Sensor Fusion (50 Hz) | Simulates the noisy sensors, filters them, estimates the position and decides the speed and steering |
| Inverse Kinematics & Wheel PI | Converts the speed command into wheel speeds and motor torques |
| Robot Multibody Plant & Road | 3D robot from the SolidWorks/URDF files, with tyres, road and boxes |
| Logging & Scopes | Saves and plots the results |

- **Sensors:** wheel encoders, gyro, camera and one front ultrasonic, all with noise.
- **Lane detection:** finds the two black tapes in a simulated camera picture.
- **Position estimate:** Extended Kalman Filter (encoders + gyro, corrected by the camera).
- **Obstacle detection:** ultrasonic with a median filter; a lane change starts at 1.10 m.

Equations, settings and noise values are in [docs/DETAILS.md](docs/DETAILS.md).

## Results (3D model, with noise and filters)

| Task | Driving time | Tape touches | Collisions |
|---|---:|---:|---:|
| 1 | 12.70 s | 0 | 0 |
| 2 | 15.18 s | 0 | 0 |

The driving time starts when the robot starts to move. On the simulation clock, which also counts the first 0.6 s of standing still for the gyro calibration, the robot crosses the 10 m line at 12.96 s in Task 1 and at 15.44 s in Task 2.

These are simulation results. The driving speeds were tuned to match our ROS 2 simulation times.

## Folders

```
robotauto_solid/
  robotauto_sim2.slx   3D Simulink model
  matlab/              settings, controller, sensors, filters and plots
  meshes/, urdf/       robot shape exported from SolidWorks
  docs/                technical details and result pictures
```

`ra_build_model.m` was used to build the model. It needs a road model (`Chassis3.slx`) that is not included here, but the saved model runs without it.
