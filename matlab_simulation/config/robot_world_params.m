function params = robot_world_params(task, overrides)
%ROBOT_WORLD_PARAMS Exact robot, sensor, world, and controller parameters
%matching the ROS 2 Jazzy / Gazebo Harmonic package (autonomous_lane).
%
%   params = robot_world_params(task)
%   params = robot_world_params(task, overrides)
%
%   Inputs:
%     task      - 1 (Task 1: single-lane following, task1_corrected.sdf)
%                 2 (Task 2: two-lane obstacle avoidance, task2_steering_test.sdf)
%     overrides - optional struct to override defaults (e.g. task1_imu_gain,
%                 imu_noise_std, wheel_slip_gain, motor_tau, initial_y, etc.)
%
%   All physical dimensions, sensor poses, update rates, track geometry,
%   obstacle coordinates, and controller gains are extracted directly from:
%     - worlds/task1_corrected.sdf
%     - worlds/task2_steering_test.sdf
%     - launch/common.py
%     - control/vision.py, perception.py, task1_race_sprint.py, task2_race.py

    if nargin < 1 || isempty(task)
        task = 1;
    end
    if nargin < 2 || isempty(overrides)
        overrides = struct();
    end

    params = struct();
    params.task = task;

    %% 1. Initial Pose (base_link in world frame, from SDF <pose>0.28 0 0.115 0 0 0</pose>)
    params.init.x = 0.28;        % [m]
    params.init.y = 0.0;         % [m]
    params.init.z = 0.115;       % [m]
    params.init.theta = 0.0;     % [rad]

    %% 2. Robot Physical & Kinematic Parameters (robotauto_solid SDF + STL meshes)
    params.robot.wheel_separation = 0.203;   % [m] DiffDrive <wheel_separation>
    params.robot.wheel_radius = 0.034;       % [m] DiffDrive <wheel_radius>
    params.robot.wheel_width = 0.027;        % [m] wheel cylinder <length>
    params.robot.x_axle = -0.059031;         % [m] rear drive axle X in base_link
    params.robot.z_axle = -0.0809;           % [m] rear drive axle Z in base_link
    % Exact wheel contact center Y positions in base_link (joint Y + collision offset)
    params.robot.y_wheel_left = 0.11468 - 0.0135;    % +0.10118 m (outer edge +0.11468)
    params.robot.y_wheel_right = -0.11506 + 0.0135;  % -0.10156 m (outer edge -0.11506)
    % Chassis bounding box from base_link.STL (in base_link frame)
    params.robot.body_x_min = -0.1221;       % [m]
    params.robot.body_x_max =  0.1279;       % [m] (front ultrasonic tip at +0.1399)
    params.robot.body_y_min = -0.0958;       % [m]
    params.robot.body_y_max =  0.0954;       % [m]
    params.robot.front_tip_x = 0.1399;       % [m] ultramiddle_Link X
    % Caster position in base_link
    params.robot.caster_pos = [0.095869, 0.00018674, -0.10706];
    params.robot.caster_radius = 0.008;      % [m]
    % Masses [kg] (for reference & dynamic documentation)
    params.robot.mass_base = 1.12;
    params.robot.mass_wheel = 0.20;
    params.robot.mass_camera = 0.02;
    params.robot.mass_caster = 0.005;
    params.robot.mass_total = 1.12 + 2*0.20 + 0.02 + 0.005; % 1.545 kg

    % Optional realistic dynamics / disturbance knobs (0 = ideal Gazebo kinematics)
    params.robot.motor_tau = 0.0;            % [s] first-order wheel velocity lag (0 = ideal)
    params.robot.wheel_slip_yaw = 0.0;       % fractional yaw slip between true & odom (e.g. 0.02)
    params.robot.wheel_slip_lat = 0.0;       % [m/rad] lateral slip sensitivity during turns
    params.robot.use_axle_offset = true;     % true: rigid-body motion around rear axle (x_axle)

    %% 3. Sensor Configuration (EXACT SDF poses & update rates)
    % Lane Camera (camera_Link + lane_camera sensor)
    params.camera.rate = 10.0;               % [Hz]
    params.camera.pose_body = [0.11287, -0.0013281, 0.13387]; % [m] relative to base_link
    params.camera.width = 240;               % [px]
    params.camera.height = 180;              % [px]
    params.camera.hfov = 1.2;                % [rad] (68.755 deg)
    params.camera.near = 0.03;               % [m]
    params.camera.far = 10.0;                % [m]
    params.camera.fx = (params.camera.width / 2) / tan(params.camera.hfov / 2);
    params.camera.fy = params.camera.fx;     % square pixels
    params.camera.cx = (params.camera.width - 1) / 2;
    params.camera.cy = (params.camera.height - 1) / 2;
    params.camera.dark_thresh = 65;          % RGB max < 65 (vision.py)
    params.camera.scanline_frac = 0.85;      % row = floor(0.85 * height)
    params.camera.noise_std = 0.0;           % [DN] optional image intensity noise (0 = clean)

    % IMU (chassis_imu)
    params.imu.rate = 30.0;                  % [Hz]
    params.imu.yaw_noise_std = 0.0;          % [rad] Gaussian noise std (SDF has no noise block)
    params.imu.yaw_bias = 0.0;               % [rad] constant heading bias

    % Wheel Odometry (DiffDrive plugin)
    params.odom.rate = 20.0;                 % [Hz]

    % Front Center Ultrasonic Proxy (gpu_lidar, Task 2)
    params.front.enabled = (task == 2);
    params.front.rate = 10.0;                % [Hz]
    params.front.pose_body = [0.1399, 0.0022119, -0.016293]; % [m] relative to base_link
    params.front.samples = 9;
    params.front.min_angle = -0.13;          % [rad]
    params.front.max_angle =  0.13;          % [rad]
    params.front.angles = linspace(-0.13, 0.13, 9);
    params.front.angle_increment = (0.13 - (-0.13)) / (9 - 1); % 0.0325 rad
    params.front.range_min = 0.05;           % [m]
    params.front.range_max = 3.0;            % [m]
    params.front.resolution = 0.01;          % [m]
    params.front.perception_half_angle = 0.07; % [rad] perception.py filter
    params.front.noise_std = 0.0;            % [m] optional Gaussian range noise

    %% 4. World & Track Geometry (task1_corrected.sdf / task2_steering_test.sdf)
    params.world.floor_x = [-3.0, 13.0];     % [m] center 5, size 16
    params.world.floor_y = [-2.0,  2.0];     % [m] center 0, size 4
    params.world.floor_rgb = uint8([178, 178, 178]); % diffuse 0.70
    params.world.sky_rgb = uint8([195, 200, 210]);
    params.world.track_x = [0.0, 10.0];      % [m] 10 m road
    params.world.lane_width = 0.40;          % [m]
    params.world.tape_width = 0.018;         % [m]
    params.world.tape_rgb = uint8([3, 3, 3]); % diffuse 0.01

    if task == 1
        params.world.tape_y = [-0.20, 0.20];
        params.world.outer_tape_y = [-0.20, 0.20];
        params.world.obstacles = struct('name', {}, 'center', {}, 'size', {}, 'rgb', {});
    elseif task == 2
        params.world.tape_y = [-0.20, 0.20, 0.60];
        params.world.outer_tape_y = [-0.20, 0.60];
        params.world.obstacles(1) = struct( ...
            'name', 'obstacle_1', ...
            'center', [4.0, 0.0, 0.13], ...
            'size',   [0.22, 0.18, 0.26], ...
            'rgb',    uint8([204, 128, 56]));
        params.world.obstacles(2) = struct( ...
            'name', 'obstacle_2', ...
            'center', [8.0, 0.4, 0.13], ...
            'size',   [0.22, 0.18, 0.26], ...
            'rgb',    uint8([204, 128, 56]));
    else
        error('robot_world_params:InvalidTask', 'Task must be 1 or 2.');
    end

    %% 5. Controller Parameters (EXACT match to launch/common.py & control/*.py)
    % Task 1 (task1_race_sprint.py)
    params.ctrl1.rate = 10.0;                % [Hz] create_timer(0.1)
    params.ctrl1.top_speed = 0.80;           % [m/s] RACE_SPEED
    params.ctrl1.accel = 0.50;               % [m/s^2] RACE_ACCEL
    params.ctrl1.launch_accel = 0.50;        % [m/s^2] LAUNCH_ACCEL
    params.ctrl1.imu_gain = 0.65;            % [rad/s per rad] TASK1_IMU_GAIN
    params.ctrl1.brake_x = 10.15;            % [m]
    params.ctrl1.brake_decel = 3.8;          % [m/s^2]
    params.ctrl1.finish_stretch_x = 8.9;     % [m]
    params.ctrl1.finish_line_x = 10.0;       % [m]

    % Task 2 (task2_race.py)
    params.ctrl2.rate = 20.0;                % [Hz] triggered by /odom
    params.ctrl2.cruise_speed = 0.80;        % [m/s]
    params.ctrl2.lane_change_speed = 0.45;   % [m/s]
    params.ctrl2.finish_speed = 0.75;        % [m/s]
    params.ctrl2.accel = 0.50;               % [m/s^2]
    params.ctrl2.decel = 1.00;               % [m/s^2]
    params.ctrl2.emergency_dist = 0.24;      % [m]
    params.ctrl2.trigger_dist_min = 0.05;    % [m]
    params.ctrl2.trigger_dist_max = 1.75;    % [m]
    params.ctrl2.trigger_hits = 2;           % consecutive 10 Hz scans
    params.ctrl2.rearm_margin = 0.42;        % [m]
    params.ctrl2.switch_length = 1.15;       % [m] cubic Hermite length
    params.ctrl2.lat_gain = 2.8;             % [rad/m]
    params.ctrl2.lat_clip = 0.40;            % [rad]
    params.ctrl2.switch_yaw_gain = 3.0;      % [rad/s per rad]
    params.ctrl2.switch_turn_clip = 1.15;    % [rad/s]
    params.ctrl2.exit_y_tol = 0.08;          % [m]
    params.ctrl2.exit_yaw_tol = 0.17;        % [rad]
    params.ctrl2.cam_gain = -0.014;          % [rad/s per px]
    params.ctrl2.imu_gain = -0.65;           % [rad/s per rad]
    params.ctrl2.normal_turn_clip = 0.65;    % [rad/s]
    params.ctrl2.finish_stretch_x = 9.0;     % [m]
    params.ctrl2.finish_yaw_gain = -2.0;     % [rad/s per rad]
    params.ctrl2.finish_turn_clip = 0.45;    % [rad/s]
    params.ctrl2.finish_line_x = 10.0;       % [m]
    params.ctrl2.wheel_limit = 0.89;         % [m/s] max wheel linear speed
    params.ctrl2.min_turn_speed = 0.015;     % [m/s]

    %% 6. Simulation Engine Settings
    params.sim.dt_phys = 0.002;              % [s] 500 Hz physics integration
    params.sim.max_time = 25.0;              % [s] safety timeout
    params.sim.seed = 42;                    % RNG seed for reproducible noise tests

    %% 7. Apply Optional Overrides
    params = apply_overrides(params, overrides);
end

function params = apply_overrides(params, ov)
    if ~isstruct(ov)
        return;
    end
    fnames = fieldnames(ov);
    for i = 1:numel(fnames)
        k = fnames{i};
        val = ov.(k);
        switch k
            case 'task1_imu_gain'
                params.ctrl1.imu_gain = val;
            case 'race_speed'
                params.ctrl1.top_speed = val;
            case 'race_accel'
                params.ctrl1.accel = val;
            case 'launch_accel'
                params.ctrl1.launch_accel = val;
            case 'imu_noise_std'
                params.imu.yaw_noise_std = val;
            case 'imu_bias'
                params.imu.yaw_bias = val;
            case 'camera_noise_std'
                params.camera.noise_std = val;
            case 'front_noise_std'
                params.front.noise_std = val;
            case 'motor_tau'
                params.robot.motor_tau = val;
            case 'wheel_slip_yaw'
                params.robot.wheel_slip_yaw = val;
            case 'wheel_slip_lat'
                params.robot.wheel_slip_lat = val;
            case 'initial_x'
                params.init.x = val;
            case 'initial_y'
                params.init.y = val;
            case 'initial_theta'
                params.init.theta = val;
            case 'max_time'
                params.sim.max_time = val;
            case 'dt_phys'
                params.sim.dt_phys = val;
            case 'seed'
                params.sim.seed = val;
            otherwise
                if isfield(params, k) && isstruct(val)
                    subf = fieldnames(val);
                    for j = 1:numel(subf)
                        params.(k).(subf{j}) = val.(subf{j});
                    end
                else
                    warning('robot_world_params:UnknownOverride', ...
                        'Ignoring unknown override field "%s".', k);
                end
        end
    end
end
