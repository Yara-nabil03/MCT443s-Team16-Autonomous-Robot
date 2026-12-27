function ctrl = task1_controller_init(params)
%TASK1_CONTROLLER_INIT Initializes state struct for Task 1 BalancedRun
%controller (exact match to control/task1_race_sprint.py).

    ctrl = struct();
    ctrl.top_speed = params.ctrl1.top_speed;
    ctrl.accel = params.ctrl1.accel;
    ctrl.launch_accel = params.ctrl1.launch_accel;
    ctrl.imu_gain = params.ctrl1.imu_gain;

    ctrl.armed = false;
    ctrl.odom_start = nan;
    ctrl.x_est = params.init.x;
    ctrl.sim_time = nan;
    ctrl.frame_time = nan;
    ctrl.imu_time = nan;
    ctrl.heading = nan;
    ctrl.start_heading = nan;
    ctrl.previous_tick = nan;

    ctrl.error = nan;
    ctrl.image_valid = false;

    ctrl.speed = 0.0;
    ctrl.finish_stretch = false;
    ctrl.finish_speed = nan;
    ctrl.crossing_time = nan;
    ctrl.braking = false;
    ctrl.done = false;
    ctrl.start_sim = nan;
    ctrl.final_sim = nan;

    % Telemetry fields (matching /demo/controller_status)
    ctrl.status = 'Waiting for sensors';
    ctrl.camera_turn = 0.0;
    ctrl.imu_turn = 0.0;
    ctrl.desired_yaw = 0.0;
    ctrl.heading_error = nan;
    ctrl.v_cmd = 0.0;
    ctrl.w_cmd = 0.0;
end
