function res = simulate_autonomous_car(task, varargin)
%SIMULATE_AUTONOMOUS_CAR Multi-rate discrete-time simulation engine
%replicating the ROS 2 Jazzy / Gazebo Harmonic autonomous_lane system.
%
%   res = simulate_autonomous_car(task)
%   res = simulate_autonomous_car(task, 'LiveDashboard', true, 'Overrides', ov)
%
%   Architecture & Rates (identical to ROS 2 / SDF):
%     - Physics & DiffDrive integration : 500 Hz (dt = 0.002 s)
%     - IMU (/imu/data)                 :  30 Hz
%     - Wheel Odometry (/odom)          :  20 Hz
%     - Lane Camera (/lane_camera/image):  10 Hz (240x180 RGB + scanline vision)
%     - Front Ultrasonic (/road/front)  :  10 Hz (Task 2, 9 rays, |a|<=0.07 rad)
%     - Task 1 Controller               :  10 Hz timer (task1_race_sprint.py)
%     - Task 2 Controller               :  20 Hz odom callback (task2_race.py)

    p = inputParser;
    addRequired(p, 'task', @(x) ismember(x, [1, 2]));
    addParameter(p, 'Overrides', struct(), @isstruct);
    addParameter(p, 'LiveDashboard', false, @islogical);
    addParameter(p, 'RealtimePace', false, @islogical);
    addParameter(p, 'PlaybackSpeed', 0.5, @(x) isnumeric(x) && x >= 0);
    addParameter(p, 'DashboardRate', 8.0, @(x) isnumeric(x) && x > 0);
    addParameter(p, 'Verbose', true, @islogical);
    parse(p, task, varargin{:});
    opts = p.Results;

    params = robot_world_params(task, opts.Overrides);
    rng(params.sim.seed);

    %% Initialize Plant & Odometry State
    plant = struct( ...
        'x', params.init.x, ...
        'y', params.init.y, ...
        'theta', params.init.theta, ...
        'v', 0.0, 'w', 0.0, ...
        'wL', 0.0, 'wR', 0.0, ...
        'phiL', 0.0, 'phiR', 0.0);

    odom_state = struct('x', 0.0, 'y', 0.0, 'theta', 0.0, 'v', 0.0, 'w', 0.0);

    %% Initialize Controller
    if task == 1
        ctrl = task1_controller_init(params);
    else
        ctrl = task2_controller_init(params);
    end

    %% Initial Sensor Warm-Up at t = 0.0 (equivalent to Gazebo startup before /start_run)
    t = 0.0;
    imu_msg = sim_imu(plant.theta, plant.w, t, params);
    cam_img = render_lane_camera(plant.x, plant.y, plant.theta, params, ~opts.LiveDashboard);
    cam_det = vision_observe_details(cam_img);
    if task == 2
        front_scan = sim_front_ultrasonic(plant.x, plant.y, plant.theta, params);
        front_dist = perception_front_range(front_scan, params);
    else
        front_scan = [];
        front_dist = inf;
    end

    if task == 1
        ctrl.odom_start = odom_state.x;
        ctrl.x_est = params.init.x;
        ctrl.sim_time = t;
        ctrl.heading = imu_msg.yaw;
        ctrl.start_heading = imu_msg.yaw;
        ctrl.imu_time = t;
        ctrl.error = cam_det.error;
        ctrl.image_valid = cam_det.valid;
        ctrl.frame_time = t;
        % One unarmed tick at t=0 sets previous_tick=0 (exact ROS 2 parity)
        [ctrl, v_cmd, w_cmd] = task1_controller_step(ctrl, params);
    else
        ctrl.theta = imu_msg.yaw;
        ctrl.times.imu = t;
        ctrl.error = cam_det.error;
        ctrl.image_ok = cam_det.valid;
        ctrl.times.lane = t;
        ctrl.distance = front_dist;
        if front_dist >= params.ctrl2.trigger_dist_min && front_dist <= params.ctrl2.trigger_dist_max
            ctrl.hits = 1;
        else
            ctrl.hits = 0;
        end
        ctrl.times.scan = t;
        % One unarmed odom tick at t=0 captures origin & last=0
        [ctrl, v_cmd, w_cmd] = task2_controller_step(ctrl, odom_state.x, odom_state.y, odom_state.theta, t, params);
    end

    % Arm controller (equivalent to `ros2 service call /start_run std_srvs/srv/Trigger '{}'`)
    ctrl.armed = true;

    %% Preallocate Telemetry Log (50 Hz = every 0.02 s)
    dt = params.sim.dt_phys;
    n_steps = round(params.sim.max_time / dt);
    log_stride = max(1, round(0.02 / dt));
    max_logs = floor(n_steps / log_stride) + 5;

    log = struct();
    log.t = zeros(max_logs, 1);
    log.x = zeros(max_logs, 1);
    log.y = zeros(max_logs, 1);
    log.theta = zeros(max_logs, 1);
    log.x_odom = zeros(max_logs, 1);
    log.y_odom = zeros(max_logs, 1);
    log.theta_odom = zeros(max_logs, 1);
    log.v_true = zeros(max_logs, 1);
    log.w_true = zeros(max_logs, 1);
    log.v_cmd = zeros(max_logs, 1);
    log.w_cmd = zeros(max_logs, 1);
    log.wL = zeros(max_logs, 1);
    log.wR = zeros(max_logs, 1);
    log.lane_error = nan(max_logs, 1);
    log.lane_valid = false(max_logs, 1);
    log.imu_yaw = zeros(max_logs, 1);
    log.heading_error = nan(max_logs, 1);
    log.desired_yaw = nan(max_logs, 1);
    log.camera_turn = nan(max_logs, 1);
    log.imu_turn = nan(max_logs, 1);
    log.front_dist = inf(max_logs, 1);
    log.switches = zeros(max_logs, 1);
    log.outer_tape_clearance = inf(max_logs, 1);
    log.outer_tape_touch = false(max_logs, 1);
    log.obstacle_clearance = inf(max_logs, 1);
    log.obstacle_collision = false(max_logs, 1);
    log.status = cell(max_logs, 1);

    k_log = 0;
    log_sample();

    %% Optional Live Sensor Dashboard + 2D Track Animation
    dash = [];
    if opts.LiveDashboard
        dash = init_dashboard(task, params);
        update_dashboard(dash, t, plant, odom_state, imu_msg, cam_img, cam_det, ...
            front_scan, front_dist, ctrl, log, k_log, params);
    end

    %% Multi-Rate Event Schedule
    next_imu   = 1.0 / params.imu.rate;
    next_odom  = 1.0 / params.odom.rate;
    next_cam   = 1.0 / params.camera.rate;
    next_scan  = 1.0 / params.front.rate;
    next_ctrl1 = 1.0 / params.ctrl1.rate;
    next_dash  = 1.0 / opts.DashboardRate;
    eps_t = 1e-9;

    wall_t0 = tic;

    for step = 1:n_steps
        t = step * dt;

        % 1. Advance differential-drive physics & encoder odometry
        [plant, odom_state] = diff_drive_step(plant, odom_state, v_cmd, w_cmd, dt, params);

        % 2. 30 Hz IMU update (/imu/data)
        if t >= next_imu - eps_t
            imu_msg = sim_imu(plant.theta, plant.w, t, params);
            if task == 1
                ctrl.heading = imu_msg.yaw;
                ctrl.imu_time = t;
            else
                ctrl.theta = imu_msg.yaw;
                ctrl.times.imu = t;
            end
            next_imu = next_imu + 1.0 / params.imu.rate;
        end

        % 3. 10 Hz Lane Camera + Scanline Vision (/lane_camera/image -> /road/lane)
        if t >= next_cam - eps_t
            cam_img = render_lane_camera(plant.x, plant.y, plant.theta, params, ~opts.LiveDashboard);
            cam_det = vision_observe_details(cam_img);
            if task == 1
                ctrl.error = cam_det.error;
                ctrl.image_valid = cam_det.valid;
                ctrl.frame_time = t;
            else
                ctrl.error = cam_det.error;
                ctrl.image_ok = cam_det.valid;
                ctrl.times.lane = t;
            end
            next_cam = next_cam + 1.0 / params.camera.rate;
        end

        % 4. 10 Hz Front Ultrasonic Perception (Task 2: /front_center/scan -> /road/front)
        if task == 2 && t >= next_scan - eps_t
            front_scan = sim_front_ultrasonic(plant.x, plant.y, plant.theta, params);
            front_dist = perception_front_range(front_scan, params);
            ctrl.distance = front_dist;
            if front_dist >= params.ctrl2.trigger_dist_min && front_dist <= params.ctrl2.trigger_dist_max
                ctrl.hits = ctrl.hits + 1;
            else
                ctrl.hits = 0;
            end
            ctrl.times.scan = t;
            next_scan = next_scan + 1.0 / params.front.rate;
        end

        % 5. 20 Hz Wheel Odometry (/odom) (+ Task 2 controller callback)
        if t >= next_odom - eps_t
            if task == 1
                ctrl.x_est = params.init.x + odom_state.x - ctrl.odom_start;
                ctrl.sim_time = t;
            else
                [ctrl, v_cmd, w_cmd] = task2_controller_step( ...
                    ctrl, odom_state.x, odom_state.y, odom_state.theta, t, params);
            end
            next_odom = next_odom + 1.0 / params.odom.rate;
        end

        % 6. 10 Hz Task 1 Controller Timer (BalancedRun.send_command)
        if task == 1 && t >= next_ctrl1 - eps_t
            [ctrl, v_cmd, w_cmd] = task1_controller_step(ctrl, params);
            next_ctrl1 = next_ctrl1 + 1.0 / params.ctrl1.rate;
        end

        % 7. Log at 50 Hz (and always on completion)
        if mod(step, log_stride) == 0 || ctrl.done
            log_sample();
        end

        % 8. Update Live Dashboard
        if opts.LiveDashboard && (t >= next_dash - eps_t || ctrl.done)
            if ~isvalid(dash.fig)
                opts.LiveDashboard = false;
            else
                update_dashboard(dash, t, plant, odom_state, imu_msg, cam_img, cam_det, ...
                    front_scan, front_dist, ctrl, log, k_log, params);
                if opts.PlaybackSpeed > 0
                    pause_needed = (t / opts.PlaybackSpeed) - toc(wall_t0);
                    if pause_needed > 0.005
                        pause(pause_needed);
                    end
                end
            end
            next_dash = next_dash + 1.0 / opts.DashboardRate;
        end

        if ctrl.done
            break;
        end
    end

    %% Trim Log Arrays
    fnames = fieldnames(log);
    for i = 1:numel(fnames)
        fn = fnames{i};
        log.(fn) = log.(fn)(1:k_log);
    end

    %% Assemble Result & Compute Section 7 Metrics
    res = struct();
    res.task = task;
    res.params = params;
    res.log = log;
    res.ctrl = ctrl;
    res.last_camera_img = cam_img;
    res.last_camera_det = cam_det;
    res.metrics = evaluate_run(res);

    if opts.Verbose
        print_summary(res);
    end

    %% Nested helper to append one log row
    function log_sample()
        k_log = k_log + 1;
        geom = wheel_and_body_geometry(plant.x, plant.y, plant.theta, params);
        log.t(k_log) = t;
        log.x(k_log) = plant.x;
        log.y(k_log) = plant.y;
        log.theta(k_log) = plant.theta;
        if task == 1
            log.x_odom(k_log) = ctrl.x_est;
            log.y_odom(k_log) = odom_state.y;
        else
            log.x_odom(k_log) = ctrl.x_est;
            log.y_odom(k_log) = ctrl.y_est;
        end
        log.theta_odom(k_log) = odom_state.theta;
        log.v_true(k_log) = plant.v;
        log.w_true(k_log) = plant.w;
        log.v_cmd(k_log) = v_cmd;
        log.w_cmd(k_log) = w_cmd;
        log.wL(k_log) = plant.wL;
        log.wR(k_log) = plant.wR;
        log.lane_error(k_log) = cam_det.error;
        log.lane_valid(k_log) = cam_det.valid;
        log.imu_yaw(k_log) = imu_msg.yaw;
        log.heading_error(k_log) = ctrl.heading_error;
        log.desired_yaw(k_log) = ctrl.desired_yaw;
        log.camera_turn(k_log) = ctrl.camera_turn;
        log.imu_turn(k_log) = ctrl.imu_turn;
        log.front_dist(k_log) = front_dist;
        if task == 2
            log.switches(k_log) = ctrl.switches;
        else
            log.switches(k_log) = 0;
        end
        log.outer_tape_clearance(k_log) = geom.outer_tape_clearance;
        log.outer_tape_touch(k_log) = geom.outer_tape_touch;
        log.obstacle_clearance(k_log) = geom.obstacle_clearance;
        log.obstacle_collision(k_log) = geom.obstacle_collision;
        log.status{k_log} = ctrl.status;
    end
end

function print_summary(res)
    m = res.metrics;
    fprintf('\n============================================================\n');
    fprintf('  MCT443s MATLAB SIMULATION SUMMARY - TASK %d\n', res.task);
    fprintf('============================================================\n');
    fprintf('  Completed cleanly     : %s\n', tf_str(m.completed));
    fprintf('  Finish crossing (x=10): %.2f s (sim)\n', m.crossing_time_true);
    fprintf('  Total run duration    : %.2f s (sim) [ROS2 ref: %.1f s]\n', ...
        m.run_duration_sim, m.ros2_ref_duration);
    fprintf('  Max lateral error     : %.2f cm (RMS: %.2f cm)\n', ...
        100 * m.max_lat_err, 100 * m.rms_lat_err);
    fprintf('  Min outer-tape clear  : %.2f cm | Touches: %d\n', ...
        100 * m.min_outer_tape_clearance, m.outer_tape_touch_count);
    if res.task == 2
        fprintf('  Min obstacle clearance: %.2f cm | Collision: %s\n', ...
            100 * m.min_obstacle_clearance, tf_str(m.obstacle_collision));
        fprintf('  Lane switches executed: %d\n', numel(res.ctrl.trigger_events));
        for i = 1:numel(res.ctrl.trigger_events)
            ev = res.ctrl.trigger_events(i);
            fprintf('    Switch #%d -> %-5s at t=%.2fs, x=%.2fm, front=%.2fm\n', ...
                ev.switch_num, ev.target_lane, ev.t, ev.x, ev.distance);
        end
    end
    fprintf('============================================================\n\n');
end

function s = tf_str(b)
    if b, s = 'YES'; else, s = 'NO'; end
end
