function [p, c] = ra_params()
% RA_PARAMS  Parameters of the "robotauto" robot (URDF in ../urdf), same
% course and mission as the reference car model, plus SENSOR NOISE and NOISE HANDLING.
%
% Geometry measured from robotauto_solid.urdf + the STL meshes.
% base_link frame: x forward, y left, z up. Reference point for the pose
% [X Y theta] = middle of the REAR (driven) axle, on the ground.
%
% >>> Switches you change for the demo:
%   c.task      1 = lane following, 2 = obstacles
%   c.noise_on  1 = noisy sensors,   0 = ideal sensors
%   c.filter_on 1 = noise handling ON (calibration, fusion, median filter)
%                0 = raw noisy sensors used directly

%% ---------------- Robot (plant) ----------------
p.r       = 0.034;     % wheel radius [m]             (wheel STL: 68 mm dia)
p.B       = 0.2027;    % wheel centre to centre [m]   (URDF joints +- tyre width/2)
p.a       = 0.155;     % rear axle -> caster [m]      (URDF caster joint)
p.m       = 1.54;      % mass [kg] (URDF: body 1, wheels 2x0.2, sensors) CHECK with team
p.x_cg    = 0.06;      % COM ahead of rear axle [m]   (estimate, CHECK)
p.Iz      = p.m*(0.25^2 + 0.19^2)/12 + p.m*p.x_cg^2;  % box estimate + parallel axis
p.g       = 9.81;
p.bv      = 0.5;       % viscous losses (same as the reference car model)
p.bw      = 0.05;
p.mu_lat  = 0.02;
p.tau_max = 0.6;       % [N m] per wheel (estimate, CHECK)
p.w_max_wheel = 260*2*pi/60;
p.n_drive = 1;
p.Kp_w    = 0.05;      % wheel-speed PI
p.Ki_w    = 0.8;
p.wheel_w = 0.027;     % tyre width (STL)
p.L_body  = 0.25;      % base plate length (STL)
p.W_body  = 0.23;      % width over the wheels (STL: +-0.115)
p.x_front = 0.199;     % rear axle -> front ultrasonic face [m]
p.x_rear  = 0.063;     % rear axle -> rear face [m]
% where the rear-axle reference point is in the base_link frame (URDF)
p.axle_in_base = [-0.059031, -0.00019, -0.0809];
p.ground_z     = -0.0809 - p.r;   % ground height in base_link frame (-0.1149)

%% ---------------- Track / obstacles (project course) ----------------
c.task      = 1;
c.lane_w    = 0.40;
c.tape_w    = 0.019;
c.track_len = 10;
c.y_right   = 0;
c.y_left    = 0.40;
c.obs       = [3.91 0; 7.91 0.40];   % [near face x, centre y]
c.obs_size  = [0.18 0.18];
c.obs_h     = 0.22;
c.x0        = 0.2;
c.demo      = 0;      % 1 moved boxes, 2 random boxes, 3 sensors off
c.sensor_on = 1;
switch c.demo
    case 1, c.obs(:,1) = [5.5; 8.5];
    case 2, rng('shuffle'); c.obs(:,1) = [3 + 2*rand; 7 + 1.5*rand];
    case 3, c.sensor_on = 0;
end
c.task2_visible = double(c.task == 2);
c.obs_color     = [1 0.5 0];
c.obs_opacity   = c.task2_visible;
c.tape_color    = [0 0 0];
c.tape2_opacity = c.task2_visible;

%% ---------------- Sensor: 1 front ultrasonic (HC-SR04 type) ----------------
% [x ahead of rear axle, y left, facing angle] from the URDF sensor joint
c.us_pos   = [0.1989  0.0024  0];             % front middle, looks ahead
c.us_max   = 2.0;           % range used by the logic [m]
c.us_min   = 0.02;
c.us_fov   = deg2rad(30);   % cone of the sensor (HC-SR04 ~ 15 deg half angle)
c.us_rays  = 9;             % rays used to model the cone
c.us_rate  = 10;            % [Hz]
c.corridor = 0.15;          % an echo counts as "in my lane" if |y_robot| < this
c.tof_x    = p.x_front;     % distance is measured from the front face
c.tof_external = 1;         % ra_controller supplies the range
c.d_thresh = 1.10;
% camera (lane detection) and encoders
c.cam_rate = 50/3;          % ~16.7 Hz (every 3rd control step)
c.cam_model = 1;            % 1 = real image + tape detection (ra_camera_image,
                            %     ra_lane_detect),  0 = true offset + noise (old)
k.W      = 240;             % image size [px] (same camera as the ROS model)
k.H      = 180;
k.f      = (k.W/2)/tan(1.2/2);   % focal length [px], 1.2 rad horizontal view
k.pitch  = 0;               % looking straight ahead (URDF)
k.pos    = [0.11287 + 0.059031, -0.0013281 + 0.00019, 0.13387 - p.ground_z];
                            % lens: ahead of rear axle, left, height [m] (URDF)
k.rows   = 130:8:178;       % rows searched for the tapes (0.48 to 1.08 m ahead)
k.dark   = 85;              % darker than this = black tape (tape 5, floor 166)
k.width_tol = 0.05;         % tape pair must be 0.40 +- 0.05 m apart
k.min_rows  = 4;            % rows needed to accept the lane
k.fit_tol   = 0.008;        % tape points must fit a straight line this well [m]
k.max_angle = deg2rad(25);  % larger lane angles are rejected
c.cam    = k;
c.road_x = [-0.5 10.5];     % tapes start / end [m] (Road subsystem)
c.enc_cpr  = 1320;          % encoder counts per wheel revolution (11 PPR x 30 gear x 4)

%% ---------------- NOISE (sensor models) ----------------
c.noise_on  = 1;
c.filter_on = 1;
c.noise_seed = 27;          % same noise every run (change for a new sequence)
n.us_sigma0    = 0.005;     % ultrasonic noise sigma = 5 mm + 1 % of range
n.us_sigma_rel = 0.01;
n.us_dropout   = 0.05;      % 5 % of pings: no echo (reads max range)
n.us_spike     = 0.03;      % 3 % of pings: false short echo
n.gyro_sigma   = 0.02;      % gyro white noise [rad/s] per sample
n.gyro_bias    = 0.015;     % constant gyro bias [rad/s] (~0.9 deg/s, MPU6050-like)
n.cam_sigma_y  = 0.006;     % camera lateral offset noise [m]
n.cam_sigma_th = deg2rad(1.5); % camera heading noise
n.cam_pixel    = 12;        % (cam_model 1) pixel brightness noise, 0..255 scale
n.cam_shake    = deg2rad(0.5); % (cam_model 1) camera shake in pitch and yaw
n.cam_miss     = 0.05;      % 5 % of frames: lane not detected
n.wheel_r_err  = 0.01;      % left encoder reads 1 % too much (wheel size error) -> drift
c.n = n;

%% ---------------- NOISE HANDLING (filters) ----------------
f.cal_time  = 0.6;          % gyro bias calibration while standing still [s]
f.k_cam_th  = 0.20;         % (legacy complementary gain; EKF computes optimal K_t)
f.k_cam_y   = 0.12;
f.cam_gate  = 0.12;         % hard sanity cap on camera lateral offset [m]
f.median_n  = 3;            % ultrasonic median filter length
f.wheel_cal = n.wheel_r_err; % odometry calibration: left-wheel scale found by
                            % driving a measured 5 m and comparing with the encoders
f.kr        = 3e-5;         % EKF right-wheel odometry error constant [m] (Lecture 9)
f.kl        = 3e-5;         % EKF left-wheel  odometry error constant [m] (Lecture 9)
f.P0        = diag([0.005^2, 0.005^2, deg2rad(0.5)^2]);   % initial pose covariance (3x3)
f.R_cam     = diag([n.cam_sigma_y^2, n.cam_sigma_th^2]);  % camera measurement noise covariance (2x2)
if c.cam_model > 0.5        % measured detector error: 2 mm and 0.5 deg (+ margin)
    f.R_cam = diag([0.003^2, deg2rad(0.6)^2]);
end
f.gate_g    = 3.5;          % EKF Mahalanobis validation gate g (nu'*S^-1*nu <= g^2)
c.f = f;

%% ---------------- Controller settings (from the reference car model / Gazebo) ----------------
g.cruise_speed            = 0.865;
g.acceleration            = 0.90;
g.deceleration            = 0.90;
g.correction_speed        = 0.28;
g.lane_error_slow         = 0.03;
g.lane_error_full_slow    = 0.22;
g.heading_slow            = 0.025;
g.heading_full_slow       = 0.185;
g.turn_rate_slow          = 0.08;
g.turn_rate_full_slow     = 0.43;
g.obstacle_slow_distance  = 1.43;
g.switch_distance         = c.d_thresh;
g.obstacle_approach_speed = 0.32;
g.lane_change_speed       = 0.63;
g.recenter_speed          = 0.26;
g.close_obstacle_distance = 0.45;
g.close_obstacle_speed    = 0.06;
g.emergency_stop_distance = 0.20;
g.finish_slow_distance    = 0.30;
g.finish_speed            = 0.40;
g.finish_control_distance = 0.955;
g.finish_deceleration     = 0.75;
g.lane_change_lookahead   = 0.26;
g.lane_change_steering_gain = 4.8;
g.lane_change_yaw_limit   = 1.50;
g.motor_rpm_limit         = 260;
g.finish_margin           = 0.10;      % extra travel [m]: X comes from the encoders only, and in Simscape
                                      % the robot ends ~7 cm short of where it thinks it is
g.goal_x                  = 10 + p.x_rear + g.finish_margin;  % rear edge clears 10 m
c.g = g;

%% ---------------- Simulation ----------------
c.dt      = 1e-3;
c.dt_ctrl = 0.02;
c.T_end   = 60;
if c.filter_on < 0.5, c.T_stop = 24;       % raw noisy sensors: slower run
elseif c.task == 1,   c.T_stop = 15;
else,                 c.T_stop = 17; end   % incl. 0.6 s calibration
c.pose0   = [c.x0; c.y_right; 0];
c.ls0     = [c.y_right; c.y_right; 0; 0; 0; 0; 0; 0; 1; 0; 0; 0];
c.cs0     = [0; 0; inf; 0; 0];
% estimator memory (37x1), see ra_controller.m
c.es0 = [c.x0; c.y_right; 0; 0; 0; 0; 0; 0; 0; 0; 0; ...
         c.us_max*ones(9,1); c.us_max*ones(3,1); c.us_max*ones(3,1); 0; 0; f.P0(:)];
end
