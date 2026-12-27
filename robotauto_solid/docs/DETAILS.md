# Technical details

How the MATLAB/Simulink simulation works: settings, results, equations, noise and filters. To run it, see the [MATLAB/Simulink guide](../README.md).

## 1. Demo Switches (`ra_params.m`)

| Switch | Values | Effect |
|---|---|---|
| `c.task` | `1` / `2` | `1` = 10 m lane following; `2` = lane change around boxes at `x = 3.91 m` (right) & `7.91 m` (left) |
| `c.noise_on` | `0` / `1` | `0` = ideal noise-free sensors; `1` = encoder, gyro, camera, and ultrasonic noise active |
| `c.filter_on` | `0` / `1` | `0` = raw noisy sensors fed straight to estimator/mission; `1` = all calibration, fusion, and filters active |
| `c.demo` | `0..3` | `0` = nominal boxes; `1` = moved boxes `[5.5; 8.5]`; `2` = random boxes; `3` = ultrasonic sensors off |
| `c.cam_model` | `0` / `1` | `1` = camera image + black-tape detection; `0` = old model (true offset + noise) |
| `c.noise_seed` | integer (`27`) | Fixed RNG seed so noisy vs filtered runs see the exact same noise sequence |

---

## 2. Verified `ra_sim` Baseline Results (with Lecture 9 EKF)

Tuned in `ra_params.m` (`cruise_speed = 0.865`, `acceleration = 0.90`, `obstacle_approach_speed = 0.32`, `lane_change_speed = 0.63`, `motor_rpm_limit = 260`, `w_max_wheel = 260 rpm`) to match the ROS 2 simulation timings (Task 1: 12.9 s, Task 2: 15.8 s). The speeds were calibrated to those times with the old camera model, so the agreement is not an independent validation. The image-based detection is more accurate, so the robot slows down less and is now slightly faster than ROS.

The robot drives an extra `g.finish_margin = 0.10 m` because X comes from the encoders only and, in Simscape, the robot ends about 7 cm short of its estimate.

**Simscape (`robotauto_sim2.slx`, noise + EKF):**

| Task | Drive time (start to stop command) | Rear axle crosses 10 m | Final X (true) | Tape touches / collisions |
|---|---:|---:|---:|:---:|
| 1 | 12.70 s | 12.36 s | 10.085 m | `0` / `0` |
| 2 | 15.18 s | 14.84 s | 10.087 m | `0` / `0` |

**Quick planar model (`ra_sim`):**

| Run | Result | Drive Time | Final `[X, Y]` | Max Pose Error | Max Heading Error | Tape Touches / Collisions |
|---|---|---:|---|---:|---:|:---:|
| Task 1, ideal (`noise=0, filter=1`) | finished | 12.68 s | `10.159 m, +0.001 m` | 0.2 cm | 0.2° | — |
| Task 1, noise + EKF (`1, 1`) | finished *(10 of 10 seeds)* | **12.70 s** *(10-seed mean 12.70 s)* | `10.158 m, +0.001 m` | 0.2 cm | 0.9° | `0` / `0` |
| Task 1, noise, no filters (`1, 0`) | finished in only 5 of 10 seeds (default seed 27: blocked by a false echo) | mean 12.74 s when finished | — | — | — | — |
| Task 2, ideal (`noise=0, filter=1`) | finished | 15.20 s | `10.159 m, +0.000 m` | 0.2 cm | 0.1° | — |
| Task 2, noise + EKF (`1, 1`) | finished *(147 of 150 seeds)* | **15.22 s** *(150-seed mean 15.21 s)* | `10.159 m, +0.001 m` | 0.9 cm | 1.0° | `0` / `0` |
| Task 2, noise, no filters (`1, 0`) | finished in 8 of 10 seeds (default seed 27: blocked by a false echo) | mean 15.36 s when finished | — | — | — | — |

All results above use the camera image and tape detection (`c.cam_model = 1`). `ra_plot_noise` draws the EKF $\pm 3\sigma$ bounds on the path and heading plots.

---

## 3. Kinematics & Dynamics

Geometry (`ra_params.m`): wheel radius $r = 0.034\text{ m}$, wheel track $B = 0.2027\text{ m}$, caster $a = 0.155\text{ m}$ ahead of rear axle, front ultrasonic face $0.199\text{ m}$ ahead of rear axle.

### Inverse Kinematics (`diff_drive_ik` & `ra_plant.m`)
Maps desired chassis twist $(v, \omega)$ from `ra_mission_step` into target left and right wheel angular speeds $[\omega_{L,\text{ref}}; \omega_{R,\text{ref}}]$:
$$\omega_{L,\text{ref}} = \frac{v - \omega\,\frac{B}{2}}{r}, \qquad \omega_{R,\text{ref}} = \frac{v + \omega\,\frac{B}{2}}{r}$$

### Forward Kinematics (`ra_controller.m`)
Reconstructs linear and angular velocity from calibrated encoder angle increments $\Delta\phi_L, \Delta\phi_R$ over $\Delta t = 0.02\text{ s}$:
$$\Delta s_L = r\,\Delta\phi_L,\quad \Delta s_R = r\,\Delta\phi_R, \qquad v_{\text{enc}} = \frac{\Delta s_L + \Delta s_R}{2\,\Delta t}, \qquad \omega_{\text{enc}} = \frac{\Delta s_R - \Delta s_L}{B\,\Delta t}$$
Combined with midpoint dead reckoning over $[\theta_{k-1}, \theta_k]$:
$$X_k = X_{k-1} + v_{\text{enc}}\cos(\theta_{\text{mid}})\,\Delta t, \qquad Y_k = Y_{k-1} + v_{\text{enc}}\sin(\theta_{\text{mid}})\,\Delta t$$

### Dynamic Equations
- **Wheel-Speed PI Controller (both Simscape & `ra_plant.m`):**
  $$e_i = \omega_{i,\text{ref}} - \omega_i, \qquad \tau_i = \text{clamp}\!\left(K_{p,w} e_i + K_{i,w}\!\int e_i\,dt,\; -\tau_{\max},\; +\tau_{\max}\right)$$
  with $K_{p,w} = 0.05$, $K_{i,w} = 0.8$, $\tau_{\max} = 0.6\text{ N}\cdot\text{m}$, and clamping anti-windup (integration pauses when saturated).
- **Simscape Multibody (`robotauto_sim2.slx`):**
  Solves the full 3D rigid-body Newton-Euler equations via `daessc` (`MaxStep = 2e-3`, `RelTol = 1e-3`). The chassis floats on a `6-DOF Joint` above an `Infinite Plane`, driven by torque inputs on `l_motor` (axis `[0 -1 0]`, sign `-1`) and `r_wheel` (axis `[0 1 0]`, sign `+1`), and supported by three `Spatial Contact Force` blocks (Smooth Spring-Damper normal force $k = 10^4\text{ N/m}$, $c = 10^2\text{ N/(m/s)}$ + Smooth Stick-Slip friction: $\mu_s = 0.9, \mu_d = 0.7$ on the two `0.034 m` tyre spheres; $\mu_s = 0.05, \mu_d = 0.02$ on the `0.008 m` caster sphere).
- **Quick Planar Plant (`ra_plant.m`):**
  2D Newton-Euler approximation integrated at `1 ms` with RK4:
  $$F_L = \frac{\tau_L}{r},\quad F_R = \frac{\tau_R}{r}, \qquad M_r = \mu_{\text{lat}}\,m g\,\frac{a}{2}\tanh\!\left(\frac{\omega}{0.05}\right)$$
  $$\dot{v} = \frac{F_L + F_R - b_v v}{m}, \qquad \dot{\omega} = \frac{(F_R - F_L)\frac{B}{2} - b_w \omega - M_r}{I_z}$$

---

## 4. Sensor Noise Models (`c.n`)

Note: `pose_true` from `Transform Sensor` is **never** passed to `ra_mission_step`; it is used strictly inside `ra_controller.m` to synthesize realistic noisy sensor readings.

1. **Wheel Encoders (`1320 CPR`, 50 Hz):**
   - Quantised to integer counts via `floor(...)` (`11 PPR × 30 gear × 4 quadrature = 1320 CPR`, ~`0.16 mm`/count).
   - Systematic **1% left-wheel scale error** (`n.wheel_r_err = 0.01`), mimicking mismatched tyre radius/pressure that causes curved drift if uncalibrated.
2. **Gyroscope (50 Hz):**
   - True yaw rate corrupted by **Gaussian white noise** ($\sigma = 0.02\text{ rad/s}$) plus a **constant bias** ($0.015\text{ rad/s} \approx 0.86^\circ/\text{s}$, MPU6050-like). Integrating an uncalibrated bias causes unbounded linear heading drift (~`14°` in 16 s).
3. **Lane Camera and Tape Detection (~16.7 Hz, every 3rd step, cruise/finish modes, `c.cam_model = 1`):**
   - `ra_camera_image.m` draws the 240x180 picture the robot would see: grey floor, black tapes, white lines and boxes that hide what is behind them. The true pose is used only to draw this picture.
   - Image noise: pixel brightness noise (`n.cam_pixel = 12` of 255), camera shake in pitch and yaw (`n.cam_shake = 0.5 deg`), and **5% missed frames** (`n.cam_miss = 0.05`).
   - `ra_lane_detect.m` uses only the image: (1) threshold dark pixels, (2) group them and keep tape-sized groups, (3) convert pixels to metres on the floor, (4) pair the left and right tapes 0.40 m apart, (5) fit a straight line through the lane centre at 7 rows, giving the offset and heading. Points that do not form a straight line are rejected.
   - Measured accuracy with noise: about 2 mm in offset and 0.5 deg in heading (standard deviation), so the EKF uses `R_cam = diag((3 mm)^2, (0.6 deg)^2)`.
   - The tapes leave the view at about x = 9.8 m, so the last part uses only the encoders and gyro.
   - `c.cam_model = 0` returns to the old model: true offset plus noise (6 mm, 1.5 deg), without an image.
4. **1 Front Ultrasonic Sensor (facing straight ahead; 10 Hz, 30° cone):**
   - Range-dependent Gaussian noise: $\sigma(d) = 5\text{ mm} + 0.01\,d$.
   - **5% dropouts** (`n.us_dropout = 0.05`): lost echo returns max range (`2.0 m`).
   - **3% false short echoes / spikes** (`n.us_spike = 0.03`): uniform random spike in `[0.02, min(r_true, 2.0)] m` (e.g., multipath/crosstalk).

---

## 5. Noise Handling & Sensor Fusion (`c.f`)

1. **Encoder Scale Calibration (`f.wheel_cal = 0.01`):**
   - Divides $\Delta\phi_L$ by $1 + 0.01$ (representing calibration over a measured 5 m straight run), eliminating systematic wheel-mismatch drift.
2. **Standstill Gyro Bias Calibration (`f.cal_time = 0.6 s`):**
   - During the first `0.6 s` (30 samples at 50 Hz) with `cmd = [0; 0]`, `ra_controller` averages `r_meas` to estimate $\hat{b}_g$. Subtracting $\hat{b}_g$ from subsequent gyro readings removes the `~0.86 deg/s` drift before the robot starts moving.
3. **Extended Kalman Filter — EKF (Lecture 9, Slides 13–23):**
   Tracks both the pose mean $\hat{x}_t = [\hat{X}; \hat{Y}; \hat{\theta}]$ and the $3\times 3$ pose covariance matrix $P_t$ (initialized to $P_0 = \text{diag}(0.005^2,\, 0.005^2,\, (0.5^\circ)^2)$):
   - **Prediction Update (50 Hz — Theorem of Total Probability):**
     Uses midpoint integration with calibrated encoder distance $\Delta s_{\text{avg}} = \frac{1}{2}(\Delta s_r + \Delta s_l)$ and bias-corrected gyro heading increment $\Delta\theta = (r_{\text{meas}} - \hat{b}_g)\,\Delta t$, then propagates covariance with the exact Lecture 9 Jacobians $F_p$ ($3\times 3$), $F_{\Delta_{rl}}$ ($3\times 2$), and wheel error model $\Sigma_\Delta = \text{diag}(k_r|\Delta s_r|,\; k_l|\Delta s_l|)$ ($k_r = k_l = 3\times 10^{-5}\text{ m}$) plus gyro noise variance $q_{\text{gyro}}$:
     $$\hat{P}_t = F_p\,P_{t-1}\,F_p^T + F_{\Delta_{rl}}\,\Sigma_\Delta\,F_{\Delta_{rl}}^T + \text{diag}(0, 0, q_{\text{gyro}})$$
   - **Measurement Update (~16.7 Hz in cruise/finish — Bayes Rule):**
     Camera observes $[Y; \theta]$ ($H = \begin{bmatrix} 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix}$) with measurement noise $R_{\text{cam}} = \text{diag}(\sigma_y^2, \sigma_\theta^2)$. Computes innovation $\nu_t$ and innovation covariance $\Sigma_{IN}$:
     $$\nu_t = \begin{bmatrix} y_{\text{cam}} - \hat{Y} \\ \text{wrap}(\theta_{\text{cam}} - \hat{\theta}) \end{bmatrix}, \qquad \Sigma_{IN} = H\hat{P}_t H^T + R_{\text{cam}}$$
   - **Mahalanobis Validation Gate (Matching, Slide 21):**
     Rejects statistical outliers before fusion if $\nu_t^T \Sigma_{IN}^{-1} \nu_t > g^2$ ($g = 3.5$) or $|\Delta y_{\text{cam}}| \ge 0.12\text{ m}$.
   - **Kalman Gain & Covariance Update (Slides 22–23):**
     $$K_t = \hat{P}_t H^T \Sigma_{IN}^{-1}, \qquad x_t = \hat{x}_t + K_t \nu_t, \qquad P_t = (I - K_t H)\hat{P}_t$$
   - *Why EKF instead of fixed gains?* $P_t$ grows automatically during blind lane changes (`mode == 1, 2`) or missed frames, so when the camera re-locks, $K_t$ automatically weights the correction higher and shrinks $\sigma_Y, \sigma_\theta$ back down.
4. **Ultrasonic Median-of-3 Filter (`f.median_n = 3`):**
   - The front ultrasonic keeps its last 3 pings and outputs their `median`. A single-ping false short spike (`0.3 m`) or single-ping dropout (`2.0 m`) is immediately rejected without smearing real obstacle approaches (unlike a moving average, which would drag the mean down on spikes).
5. **Obstacle Detection Debounce (`ms(7) >= 2`):**
   - Even after the median filter, `ra_mission_step` requires **2 consecutive** filtered in-corridor readings (`|y_robot| < 0.15 m`) within `(0.20, 1.10] m` to trigger a lane change (and **3 consecutive** clear readings `> 1.5 m` past the box to re-arm).

---

## 6. Important Note on URDF Masses & Inertias

The SolidWorks-exported `urdf/robotauto_solid.urdf` contained **identical placeholder inertia values** on every link (`COM = [-0.078528, 0.093945, 0.0095205]`, `ixx = 2.08e-4, ...`). `ra_build_model.m` replaces them with geometric estimates:
- `base_link`: `1.0 kg`, STL volume centroid (divergence theorem), box inertia `[0.25, 0.19, 0.195] m`.
- `lwheel_Link`, `rwheel_Link`: `0.2 kg` each, solid-cylinder inertia (`r = 0.034 m`, `w = 0.027 m`).
- Sensors & caster (`camera_Link`, `caster_Link`, ultrasonic links; the CAD file has 3 ultrasonic holders but the car uses only the front one, so the two side ones are not in the Simulink model): `0.02–0.03 kg`, bounding-box centroids & box inertias (`~1.54 kg` total).

**Before physical deployment or final validation, get the actual SolidWorks mass properties (mass, COM, inertia tensor per link) and real motor specs (`tau_max`, `w_max_wheel`)** to update `ra_params.m` and `ra_build_model.m`.
