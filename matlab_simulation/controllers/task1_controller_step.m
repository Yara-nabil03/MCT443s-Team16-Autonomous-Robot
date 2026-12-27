function [ctrl, v_cmd, w_cmd] = task1_controller_step(ctrl, params)
%TASK1_CONTROLLER_STEP Line-for-line MATLAB port of BalancedRun.send_command()
%from control/task1_race_sprint.py (runs at 10 Hz).

    dt = 0.0;
    if ~isnan(ctrl.sim_time) && ~isnan(ctrl.previous_tick)
        dt = max(0.0, min(0.2, ctrl.sim_time - ctrl.previous_tick));
    end
    ctrl.previous_tick = ctrl.sim_time;

    target = 0.0;
    v_cmd = 0.0;
    w_cmd = 0.0;
    camera_turn = 0.0;
    imu_turn = 0.0;

    if ctrl.done
        ctrl.status = 'Finished';
        ctrl.camera_turn = 0.0;
        ctrl.imu_turn = 0.0;
        ctrl.v_cmd = 0.0;
        ctrl.w_cmd = 0.0;
        return;
    end

    if ~ctrl.armed
        is_ready = ~isnan(ctrl.sim_time) && ...
                   ~isnan(ctrl.imu_time) && abs(ctrl.sim_time - ctrl.imu_time) < 0.5 && ...
                   ~isnan(ctrl.frame_time) && abs(ctrl.sim_time - ctrl.frame_time) < 0.35 && ...
                   ctrl.image_valid && ~isnan(ctrl.error);
        if is_ready
            ctrl.status = 'Ready - call /start_run';
        else
            ctrl.status = 'Waiting for sensors';
        end
        ctrl.v_cmd = 0.0;
        ctrl.w_cmd = 0.0;
        return;
    end

    if isnan(ctrl.sim_time)
        status = 'Waiting for odometry';
    elseif ctrl.x_est >= params.ctrl1.brake_x || ctrl.braking
        ctrl.braking = true;
        target = max(0.0, ctrl.speed - params.ctrl1.brake_decel * dt);
        ctrl.done = (target == 0.0);
        if ctrl.done
            status = 'Stopped beyond finish';
        else
            status = 'Braking beyond finish';
        end
    elseif isnan(ctrl.imu_time) || (ctrl.sim_time - ctrl.imu_time) > 0.5
        status = 'Waiting for IMU';
    elseif ~ctrl.finish_stretch && (isnan(ctrl.frame_time) || (ctrl.sim_time - ctrl.frame_time) > 0.35)
        status = 'Waiting for camera';
    elseif ~ctrl.finish_stretch && ~ctrl.image_valid
        status = 'Waiting for a valid camera image';
    elseif ctrl.finish_stretch || (ctrl.x_est >= params.ctrl1.finish_stretch_x && isnan(ctrl.error))
        ctrl.finish_stretch = true;
        angle = ctrl.start_heading - ctrl.heading;
        w_cmd = max(-0.25, min(0.25, 1.5 * atan2(sin(angle), cos(angle))));
        imu_turn = w_cmd;
        if isnan(ctrl.finish_speed)
            ctrl.finish_speed = min(ctrl.top_speed, max(ctrl.speed, 0.65));
        end
        target = ctrl.finish_speed;
        status = 'IMU finish stretch';
    elseif isnan(ctrl.error)
        status = 'Waiting for both tape boundaries';
    else
        err_abs = abs(ctrl.error);
        target = max(0.20, 1.50 - 0.20 * max(0.0, err_abs - 2.0));
        % Apply extra speed only when the camera sees a centered car
        boost = min(1.0, max(0.0, (3.0 - err_abs) / 2.0));
        target = min(ctrl.top_speed, target + max(0.0, ctrl.top_speed - 1.50) * boost);
        if err_abs > 6.0
            target = 0.08;
            if ctrl.error > 0
                w_cmd = -0.35;
            else
                w_cmd = 0.35;
            end
        elseif err_abs > 1.0
            w_cmd = -0.006 * ctrl.error;
        end
        camera_turn = w_cmd;
        angle = ctrl.start_heading - ctrl.heading;
        imu_turn = max(-0.15, min(0.15, ctrl.imu_gain * atan2(sin(angle), cos(angle))));
        w_cmd = max(-0.35, min(0.35, camera_turn + imu_turn));
        status = sprintf('Camera + IMU | error %+.1f px', ctrl.error);
    end

    % Speed ramping (exact match to task1_race_sprint.py lines 145-152)
    if target == 0.0
        ctrl.speed = 0.0;
    elseif target > ctrl.speed
        if ctrl.speed < 0.3
            acceleration = min(ctrl.launch_accel, ctrl.accel);
        else
            acceleration = ctrl.accel;
        end
        ctrl.speed = min(target, ctrl.speed + acceleration * dt);
    else
        if ctrl.braking
            deceleration = params.ctrl1.brake_decel;
        else
            deceleration = 1.0;
        end
        ctrl.speed = max(target, ctrl.speed - deceleration * dt);
    end

    % Finish line crossing detection (x = 10.0 m)
    if ctrl.x_est >= params.ctrl1.finish_line_x && isnan(ctrl.crossing_time) && ~isnan(ctrl.start_sim)
        ctrl.crossing_time = ctrl.sim_time - ctrl.start_sim;
    end

    v_cmd = ctrl.speed;
    if ctrl.speed > 0.0 && isnan(ctrl.start_sim)
        ctrl.start_sim = ctrl.sim_time;
    end
    if ctrl.done && ~isnan(ctrl.start_sim)
        ctrl.final_sim = ctrl.sim_time - ctrl.start_sim;
    end

    % Save telemetry
    ctrl.status = status;
    ctrl.camera_turn = camera_turn;
    ctrl.imu_turn = imu_turn;
    ctrl.desired_yaw = 0.0;
    if ~isnan(ctrl.heading) && ~isnan(ctrl.start_heading)
        ang_err = ctrl.start_heading - ctrl.heading;
        ctrl.heading_error = atan2(sin(ang_err), cos(ang_err));
    else
        ctrl.heading_error = nan;
    end
    ctrl.v_cmd = v_cmd;
    ctrl.w_cmd = w_cmd;
end
