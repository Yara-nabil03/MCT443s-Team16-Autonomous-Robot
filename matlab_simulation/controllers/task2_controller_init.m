function ctrl = task2_controller_init(params)
%TASK2_CONTROLLER_INIT Initializes state struct for Task 2 Avoid controller
%(exact match to control/task2_race.py).

    ctrl = struct();
    ctrl.armed = false;
    ctrl.origin = [];      % [ox, oy, oa] captured on first /odom
    ctrl.last = nan;       % last /odom timestamp
    ctrl.x_est = params.init.x;
    ctrl.y_est = params.init.y;

    ctrl.times = struct('lane', -inf, 'imu', -inf, 'scan', -inf);
    ctrl.theta = nan;
    ctrl.error = nan;
    ctrl.image_ok = false;
    ctrl.distance = inf;
    ctrl.hits = 0;

    ctrl.speed = 0.0;
    ctrl.switches = 0;
    ctrl.changing = false;
    ctrl.x0 = 0.0;
    ctrl.y0 = 0.0;
    ctrl.goal = 0.0;
    ctrl.rearm = -inf;

    ctrl.done = false;
    ctrl.start_sim = nan;
    ctrl.final_sim = nan;
    ctrl.crossed = false;
    ctrl.crossing_time = nan;

    % Telemetry fields (matching /demo/controller_status)
    ctrl.status = 'Waiting for sensors';
    ctrl.camera_turn = nan;
    ctrl.imu_turn = nan;
    ctrl.desired_yaw = nan;
    ctrl.heading_error = nan;
    ctrl.v_cmd = 0.0;
    ctrl.w_cmd = 0.0;

    % Log lane-change trigger events for verification & report tables
    ctrl.trigger_events = struct('switch_num', {}, 't', {}, 'x', {}, 'y', {}, ...
        'distance', {}, 'target_lane', {});
end
