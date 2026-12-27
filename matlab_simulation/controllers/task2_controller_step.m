function [ctrl, v_cmd, w_cmd] = task2_controller_step(ctrl, odom_x, odom_y, odom_yaw, t, params)
%TASK2_CONTROLLER_STEP Line-for-line MATLAB port of Avoid.odom() and
%Avoid.plan() from control/task2_race.py (runs at 20 Hz on /odom).
%
%   Note: ctrl.hits and ctrl.distance are updated separately at 10 Hz when
%   each /road/front message arrives, matching ROS 2 callback timing.

    if isempty(ctrl.origin)
        ctrl.origin = [odom_x, odom_y, odom_yaw];
    end
    ox = ctrl.origin(1);
    oy = ctrl.origin(2);
    oa = ctrl.origin(3);
    dx = odom_x - ox;
    dy = odom_y - oy;
    x = params.init.x + cos(oa) * dx + sin(oa) * dy;
    y = -sin(oa) * dx + cos(oa) * dy;
    ctrl.x_est = x;
    ctrl.y_est = y;

    if isnan(ctrl.last)
        dt = 0.0;
    else
        dt = max(0.0, min(0.2, t - ctrl.last));
    end
    ctrl.last = t;

    v_cmd = 0.0;
    w_cmd = 0.0;
    state = 'Waiting for fresh sensors';
    ctrl.camera_turn = nan;
    ctrl.imu_turn = nan;
    ctrl.desired_yaw = nan;
    ctrl.heading_error = nan;

    if ctrl.done
        ctrl.status = 'Finished';
        ctrl.v_cmd = 0.0;
        ctrl.w_cmd = 0.0;
        return;
    end

    if ~ctrl.armed
        is_ready = abs(t - ctrl.times.lane) < 0.5 && ...
                   abs(t - ctrl.times.imu) < 0.5 && ...
                   abs(t - ctrl.times.scan) < 0.5 && ...
                   ctrl.image_ok && isfinite(ctrl.error) && ~isnan(ctrl.distance);
        if is_ready
            ctrl.status = 'Ready - call /start_run';
        else
            ctrl.status = 'Waiting for sensors';
        end
        ctrl.v_cmd = 0.0;
        ctrl.w_cmd = 0.0;
        return;
    end

    sensors_fresh = abs(t - ctrl.times.lane) < 0.5 && ...
                    abs(t - ctrl.times.imu) < 0.5 && ...
                    abs(t - ctrl.times.scan) < 0.5 && ...
                    ctrl.image_ok && ~isnan(ctrl.distance);

    if sensors_fresh
        [ctrl, target, turn, state] = plan_task2(ctrl, x, y, t, params);

        if target > 0.0 || strcmp(state, 'Braking')
            if target > ctrl.speed
                rate = params.ctrl2.accel;
            else
                rate = params.ctrl2.decel;
            end
            ctrl.speed = ctrl.speed + clip_val(target - ctrl.speed, rate * dt);
        else
            ctrl.speed = 0.0;
        end

        v_cmd = ctrl.speed;
        wheel_limit = params.ctrl2.wheel_limit;
        half_track = params.robot.wheel_separation / 2.0;
        turn_limit = max(0.0, (wheel_limit - abs(ctrl.speed)) / half_track);
        if ctrl.speed > params.ctrl2.min_turn_speed
            w_cmd = clip_val(turn, turn_limit);
        else
            w_cmd = 0.0;
        end

        if isnan(ctrl.start_sim) && ctrl.speed > 0.0
            ctrl.start_sim = t;
        end
        if strcmp(state, 'Braking') && ctrl.speed < 0.001
            ctrl.done = true;
            ctrl.final_sim = t - ctrl.start_sim;
        end
    else
        ctrl.speed = 0.0;
    end

    ctrl.status = state;
    ctrl.v_cmd = v_cmd;
    ctrl.w_cmd = w_cmd;
end

function [ctrl, target, turn, state] = plan_task2(ctrl, x, y, t, params)
    c = params.ctrl2;

    if ctrl.distance < c.emergency_dist
        target = 0.0; turn = 0.0; state = 'Obstacle too close';
        return;
    end

    if ctrl.switches < 2 && ~ctrl.changing && x > ctrl.rearm && ctrl.hits >= c.trigger_hits
        ctrl.switches = ctrl.switches + 1;
        ctrl.changing = true;
        ctrl.x0 = x;
        ctrl.y0 = y;
        if ctrl.switches == 1
            ctrl.goal = 0.4;
            tgt_name = 'left';
        else
            ctrl.goal = 0.0;
            tgt_name = 'right';
        end
        ctrl.rearm = x + ctrl.distance + c.rearm_margin;

        ev = struct('switch_num', ctrl.switches, 't', t, 'x', x, 'y', y, ...
                    'distance', ctrl.distance, 'target_lane', tgt_name);
        ctrl.trigger_events(end + 1) = ev;
    end

    if ctrl.changing
        % Cubic Hermite path with zero endpoint slope. Heading comes from IMU.
        length_m = c.switch_length;
        u = min(1.0, max(0.0, (x - ctrl.x0) / length_m));
        span = ctrl.goal - ctrl.y0;
        ref = ctrl.y0 + span * u * u * (3.0 - 2.0 * u);
        slope = span * 6.0 * u * (1.0 - u) / length_m;
        desired = atan2(slope, 1.0) + clip_val(c.lat_gain * (ref - y), c.lat_clip);
        ctrl.desired_yaw = desired;
        ctrl.heading_error = atan2(sin(desired - ctrl.theta), cos(desired - ctrl.theta));
        turn = clip_val(c.switch_yaw_gain * ctrl.heading_error, c.switch_turn_clip);
        ctrl.imu_turn = turn;

        if u == 1.0 && abs(y - ctrl.goal) < c.exit_y_tol && ...
                abs(ctrl.theta) < c.exit_yaw_tol && isfinite(ctrl.error)
            ctrl.changing = false;
            ctrl.hits = 0;
        end
        target = c.lane_change_speed;
        state = 'Changing lane';
        return;
    end

    if x >= c.finish_line_x && ctrl.switches == 2
        if ~ctrl.crossed && ~isnan(ctrl.start_sim)
            ctrl.crossing_time = t - ctrl.start_sim;
            ctrl.crossed = true;
        end
        target = 0.0; turn = 0.0; state = 'Braking';
        return;
    end

    if x >= c.finish_stretch_x && ctrl.switches == 2 && ~isfinite(ctrl.error)
        ctrl.desired_yaw = 0.0;
        ctrl.heading_error = -ctrl.theta;
        ctrl.imu_turn = clip_val(c.finish_yaw_gain * ctrl.theta, c.finish_turn_clip);
        target = c.finish_speed;
        turn = ctrl.imu_turn;
        state = 'IMU finish stretch';
        return;
    end

    if ~isfinite(ctrl.error)
        target = 0.0; turn = 0.0; state = 'Waiting for lane tapes';
        return;
    end

    ctrl.desired_yaw = 0.0;
    ctrl.heading_error = -ctrl.theta;
    ctrl.camera_turn = c.cam_gain * ctrl.error;
    ctrl.imu_turn = c.imu_gain * ctrl.theta;
    target = c.cruise_speed;
    turn = clip_val(ctrl.camera_turn + ctrl.imu_turn, c.normal_turn_clip);
    state = 'Camera lane following';
end

function y = clip_val(x, limit)
    y = min(limit, max(-limit, x));
end
