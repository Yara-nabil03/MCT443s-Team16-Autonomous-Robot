function m = evaluate_run(res)
%EVALUATE_RUN Computes MCT443s Section 7 Performance Evaluation metrics
%from a completed simulation result struct.
%
%   Metrics computed:
%     - Task completion & ROS 2 reference duration comparison
%     - Finish line crossing time (both controller odom estimate & true x=10)
%     - Lane-keeping lateral error (RMS & max during lane-following segments)
%     - Wheel-to-outer-tape minimum clearance & touch count (Section 7.2)
%     - Obstacle minimum clearance & collision flag (Task 2)
%     - Peak linear/angular velocity & wheel speeds

    log = res.log;
    ctrl = res.ctrl;
    task = res.task;

    m = struct();
    m.completed = ctrl.done;
    m.ros2_ref_duration = 13.4 * (task == 1) + 16.4 * (task == 2);

    if ~isnan(ctrl.final_sim)
        m.run_duration_sim = ctrl.final_sim;
    elseif ~isnan(ctrl.start_sim)
        m.run_duration_sim = log.t(end) - ctrl.start_sim;
    else
        m.run_duration_sim = log.t(end);
    end

    m.crossing_time_odom = ctrl.crossing_time;

    % True crossing time when base_link x crosses 10.0 m (linear interpolation)
    idx_cross = find(log.x >= 10.0, 1, 'first');
    if ~isempty(idx_cross) && ~isnan(ctrl.start_sim)
        if idx_cross > 1
            x1 = log.x(idx_cross - 1); x2 = log.x(idx_cross);
            t1 = log.t(idx_cross - 1); t2 = log.t(idx_cross);
            frac = (10.0 - x1) / max(1e-12, x2 - x1);
            t_cross = t1 + frac * (t2 - t1);
        else
            t_cross = log.t(idx_cross);
        end
        m.crossing_time_true = t_cross - ctrl.start_sim;
    else
        m.crossing_time_true = nan;
    end

    % Lateral lane-keeping error on the track (0 <= x <= 10 m)
    on_track = (log.x >= 0.0) & (log.x <= 10.0);
    if task == 1
        lat_err = log.y(on_track) - 0.0;
    else
        % Evaluate lane-keeping error while NOT actively changing lanes
        not_changing = on_track & ~strcmp(log.status, 'Changing lane');
        y_ref = zeros(size(log.y));
        y_ref(log.switches == 1) = 0.4; % left lane
        lat_err = log.y(not_changing) - y_ref(not_changing);
    end

    if ~isempty(lat_err)
        m.rms_lat_err = sqrt(mean(lat_err .^ 2));
        m.max_lat_err = max(abs(lat_err));
    else
        m.rms_lat_err = nan;
        m.max_lat_err = nan;
    end

    % Section 7.2 tape-touch & clearance evaluation
    m.min_outer_tape_clearance = min(log.outer_tape_clearance);
    % Count distinct touch events (rising edges of outer_tape_touch)
    touch_vec = [false; log.outer_tape_touch(:)];
    m.outer_tape_touch_count = sum(diff(touch_vec) == 1);

    % Obstacle clearance & collision check
    m.min_obstacle_clearance = min(log.obstacle_clearance);
    m.obstacle_collision = any(log.obstacle_collision);

    % Kinematics & actuator summary
    m.max_speed = max(abs(log.v_true));
    m.max_omega = max(abs(log.w_true));
    R = res.params.robot.wheel_radius;
    m.max_wheel_speed = max(max(abs(log.wL)), max(abs(log.wR))) * R;
    m.max_odom_y_error = max(abs(log.y - log.y_odom));
end
