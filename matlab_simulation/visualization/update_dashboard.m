function update_dashboard(dash, t, plant, odom_state, imu_msg, cam_img, cam_det, ...
                          front_scan, front_dist, ctrl, log, k_log, params)
%UPDATE_DASHBOARD Refreshes the live camera overlay, telemetry readout, and
%2D track animation during simulation.

    if ~isvalid(dash.fig)
        return;
    end

    %% 1. Update Camera Frame + Vision Overlays
    set(dash.h_img, 'CData', cam_img);
    row1 = cam_det.row + 1;
    if ~isempty(cam_det.centers)
        set(dash.h_cands, 'XData', cam_det.centers + 1, 'YData', repmat(row1, size(cam_det.centers)));
    else
        set(dash.h_cands, 'XData', nan, 'YData', nan);
    end
    if ~isempty(cam_det.pair)
        a = cam_det.pair(1); b = cam_det.pair(2);
        set(dash.h_pair, 'XData', [a, b] + 1, 'YData', [row1, row1]);
        set(dash.h_center, 'XData', (a + b) / 2 + 1, 'YData', row1);
        cap = sprintf('LANE DETECTED  |  Error: %+.1f px (320-norm)  |  Green: pair, Red: center, Blue: img mid', cam_det.error);
        set(dash.h_cam_caption, 'String', cap, 'Color', [0.39, 0.86, 0.49]);
    else
        set(dash.h_pair, 'XData', nan, 'YData', nan);
        set(dash.h_center, 'XData', nan, 'YData', nan);
        set(dash.h_cam_caption, 'String', 'NO VALID TAPE PAIR (Finish stretch / switching)', 'Color', [1.0, 0.72, 0.31]);
    end

    %% 2. Update Telemetry Text Panel
    set(dash.h_state, 'String', sprintf('State: %s', ctrl.status));

    if dash.task == 1
        front_str = 'Not used in Task 1';
        odom_x_disp = ctrl.x_est;
        odom_y_disp = odom_state.y;
    else
        if isinf(front_dist)
            front_str = 'No return (>3.00 m)  [1.75 m trigger | 0.24 m stop]';
        elseif isnan(front_dist)
            front_str = 'Invalid';
        else
            front_str = sprintf('%+.2f m  (hits=%d/2, switches=%d/2)', front_dist, ctrl.hits, ctrl.switches);
        end
        odom_x_disp = ctrl.x_est;
        odom_y_disp = ctrl.y_est;
    end

    if ~isnan(ctrl.start_sim)
        sim_elapsed = t - ctrl.start_sim;
    else
        sim_elapsed = 0.0;
    end

    lines = {
        sprintf('IMU /imu/data')
        sprintf('  Yaw            : %+6.2f deg   | Target yaw : %s', rad2deg(imu_msg.yaw), fmt_deg(ctrl.desired_yaw))
        sprintf('  Heading error  : %s', fmt_deg(ctrl.heading_error))
        sprintf(' ')
        sprintf('CONTROLLER STEERING TERMS')
        sprintf('  Camera term    : %s rad/s', fmt_val(ctrl.camera_turn, 3))
        sprintf('  IMU/path term  : %s rad/s', fmt_val(ctrl.imu_turn, 3))
        sprintf('  Final ang cmd  : %+7.3f rad/s', ctrl.w_cmd)
        sprintf(' ')
        sprintf('FRONT RANGE /road/front')
        sprintf('  Distance       : %s', front_str)
        sprintf(' ')
        sprintf('WHEEL ODOMETRY /odom & TRUE POSE')
        sprintf('  Odom  X, Y     : %+6.2f m, %+6.2f m | Odom yaw: %+6.2f deg', odom_x_disp, odom_y_disp, rad2deg(odom_state.theta))
        sprintf('  True  X, Y     : %+6.2f m, %+6.2f m | Speed   : %+5.2f m/s', plant.x, plant.y, plant.v)
        sprintf('  Sim Elapsed    : %6.2f s (t = %.2f s)', sim_elapsed, t)
    };
    set(dash.h_telemetry, 'String', lines);

    %% 3. Update Top-Down 2D World Animation
    set(dash.h_traj, 'XData', log.x(1:k_log), 'YData', log.y(1:k_log));
    geom = wheel_and_body_geometry(plant.x, plant.y, plant.theta, params);
    set(dash.h_body, 'XData', geom.body_world(1, :), 'YData', geom.body_world(2, :));
    set(dash.h_lw, 'XData', geom.left_wheel_world(1, :), 'YData', geom.left_wheel_world(2, :));
    set(dash.h_rw, 'XData', geom.right_wheel_world(1, :), 'YData', geom.right_wheel_world(2, :));

    if dash.task == 2 && ~isempty(front_scan)
        for i = 1:numel(dash.h_rays)
            set(dash.h_rays(i), 'XData', [front_scan.origin(1), front_scan.end_x(i)], ...
                'YData', [front_scan.origin(2), front_scan.end_y(i)]);
        end
    end

    drawnow limitrate;
end

function s = fmt_val(v, prec)
    if isempty(v) || isnan(v)
        s = '   --  ';
    elseif isinf(v)
        s = '  Inf  ';
    else
        s = sprintf(['%+7.' num2str(prec) 'f'], v);
    end
end

function s = fmt_deg(v)
    if isempty(v) || isnan(v)
        s = '  --  ';
    else
        s = sprintf('%+6.2f deg', rad2deg(v));
    end
end
