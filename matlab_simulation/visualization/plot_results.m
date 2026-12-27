function f = plot_results(res, varargin)
%PLOT_RESULTS Generates ONE clean, compact summary figure for Task 1 or Task 2.
%
%   f = plot_results(res)
%   f = plot_results(res, 'SaveDir', 'results', 'Prefix', 'task1')

    p = inputParser;
    addRequired(p, 'res', @isstruct);
    addParameter(p, 'SaveDir', '', @ischar);
    addParameter(p, 'Prefix', sprintf('task%d', res.task), @ischar);
    parse(p, res, varargin{:});
    opts = p.Results;

    log = res.log;
    params = res.params;
    m = res.metrics;
    task = res.task;

    f = figure('Name', sprintf('MCT443s Task %d Summary', task), ...
        'NumberTitle', 'off', 'Color', 'w', 'Position', [120, 90, 980, 620]);

    %% 1. Top-Down Trajectory (with Tapes, Obstacles, Finish Line)
    subplot(3, 1, 1); hold on; grid on;
    ht = 0.5 * params.world.tape_width;
    for i = 1:numel(params.world.tape_y)
        yt = params.world.tape_y(i);
        rectangle('Position', [0, yt - ht, 10.0, params.world.tape_width], ...
            'FaceColor', [0.1 0.1 0.1], 'EdgeColor', 'none');
    end
    for k = 1:numel(params.world.obstacles)
        obs = params.world.obstacles(k);
        rectangle('Position', [obs.center(1) - 0.5*obs.size(1), obs.center(2) - 0.5*obs.size(2), ...
            obs.size(1), obs.size(2)], 'FaceColor', [0.80 0.50 0.22], 'EdgeColor', [0.35 0.18 0.05]);
    end
    plot(log.x, log.y, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Robot Path');
    if task == 2
        for i = 1:numel(res.ctrl.trigger_events)
            ev = res.ctrl.trigger_events(i);
            plot(ev.x, ev.y, 'kp', 'MarkerSize', 10, 'MarkerFaceColor', [1 0.85 0], ...
                'DisplayName', sprintf('Switch #%d (d=%.2fm)', ev.switch_num, ev.distance));
        end
    end
    xline(10.0, 'r--', 'HandleVisibility', 'off');
    xlim([0, 10.5]);
    if task == 1, ylim([-0.28, 0.28]); else, ylim([-0.30, 0.70]); end
    xlabel('World X [m]'); ylabel('World Y [m]');
    title(sprintf('Task %d Trajectory | Duration: %.2f s (ROS2 ref: %.1f s) | Min Tape Clr: %.2f cm', ...
        task, m.run_duration_sim, m.ros2_ref_duration, 100 * m.min_outer_tape_clearance));
    legend('Location', 'best');

    %% 2. Control Commands (/cmd_vel)
    subplot(3, 1, 2); hold on; grid on;
    plot(log.t, log.v_cmd, 'b-', 'LineWidth', 1.6, 'DisplayName', 'Linear Speed v [m/s]');
    plot(log.t, log.w_cmd, 'r-', 'LineWidth', 1.4, 'DisplayName', 'Angular Rate \omega [rad/s]');
    xlabel('Simulation Time [s]'); ylabel('Command');
    title('Velocity & Steering Commands (/cmd\_vel)');
    legend('Location', 'best');

    %% 3. Perception Signal (Lane Error for Task 1, Front Range & Heading for Task 2)
    subplot(3, 1, 3); hold on; grid on;
    if task == 1
        plot(log.t, log.lane_error, 'r-', 'LineWidth', 1.4, 'DisplayName', 'Camera Lane Error [px]');
        plot(log.t, rad2deg(log.imu_yaw), 'b--', 'LineWidth', 1.3, 'DisplayName', 'IMU Yaw [deg]');
        yline(0, 'k:', 'HandleVisibility', 'off');
        ylabel('Error / Yaw');
        title('Camera Lane Error & IMU Heading');
        legend('Location', 'best');
    else
        fd = log.front_dist;
        fd(~isfinite(fd)) = params.front.range_max;
        plot(log.t, fd, 'Color', [0.9 0.45 0.0], 'LineWidth', 1.6, 'DisplayName', 'Front Range (/road/front) [m]');
        yline(params.ctrl2.trigger_dist_max, 'r--', '1.75 m Trigger');
        ylim([0, 3.2]);
        ylabel('Distance [m]');
        title('Front Ultrasonic Distance & Lane-Change Triggers');
        legend('Location', 'best');
    end
    xlabel('Simulation Time [s]');

    if ~isempty(opts.SaveDir)
        if ~exist(opts.SaveDir, 'dir')
            mkdir(opts.SaveDir);
        end
        exportgraphics(f, fullfile(opts.SaveDir, sprintf('%s_summary.png', opts.Prefix)), 'Resolution', 180);
    end
end
