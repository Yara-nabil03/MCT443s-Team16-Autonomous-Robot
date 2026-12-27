function dash = init_dashboard(task, params)
%INIT_DASHBOARD Creates a live dual-view MATLAB dashboard replicating:
%  1. sensor_dashboard.py (live 240x180 camera feed with scanline/tape pair
%     overlay + live ROS 2-style sensor & controller telemetry panel)
%  2. Top-down 2D Gazebo-equivalent track view showing the 10 m road, black
%     tapes, obstacles, robot chassis, left/right wheels, ultrasonic beam
%     cone (Task 2), and trajectory trace.

    dash = struct();
    dash.task = task;

    bg = [25, 29, 35] / 255;
    panel_bg = [34, 40, 48] / 255;

    dash.fig = figure( ...
        'Name', sprintf('MCT443s Task %d | MATLAB Live Simulation & Sensor Dashboard', task), ...
        'NumberTitle', 'off', ...
        'Color', bg, ...
        'Position', [80, 60, 1280, 760]);

    %% Top-Left: Live Camera View (/lane_camera/image + vision.py overlay)
    dash.ax_cam = axes('Parent', dash.fig, 'Units', 'normalized', ...
        'Position', [0.03, 0.43, 0.44, 0.48], 'Color', [0 0 0]);
    dash.h_img = image(zeros(params.camera.height, params.camera.width, 3, 'uint8'), ...
        'Parent', dash.ax_cam);
    axis(dash.ax_cam, 'image');
    hold(dash.ax_cam, 'on');
    set(dash.ax_cam, 'XTick', [], 'YTick', [], 'Box', 'on', 'XColor', [0.4 0.45 0.5], 'YColor', [0.4 0.45 0.5]);
    title(dash.ax_cam, 'CAMERA /lane\_camera/image (240x180) + Scanline Overlay', ...
        'Color', [0.92 0.92 0.92], 'FontWeight', 'bold', 'FontSize', 10);

    W = params.camera.width;
    H = params.camera.height;
    row1 = floor(0.85 * H) + 1;
    mid1 = (W - 1) / 2 + 1;

    % Static guide lines matching sensor_dashboard.py colors:
    % Blue-cyan center line, yellow scanline
    plot(dash.ax_cam, [mid1, mid1], [1, H], '-', 'Color', [0.20, 0.63, 1.0], 'LineWidth', 1.2);
    plot(dash.ax_cam, [1, W], [row1, row1], '-', 'Color', [1.0, 0.86, 0.0], 'LineWidth', 1.2);
    dash.h_cands = plot(dash.ax_cam, nan, nan, 'o', 'MarkerSize', 5, ...
        'MarkerEdgeColor', [1.0, 0.63, 0.0], 'MarkerFaceColor', [1.0, 0.63, 0.0]);
    dash.h_pair = plot(dash.ax_cam, nan, nan, 'o', 'MarkerSize', 8, ...
        'MarkerEdgeColor', [0.0, 1.0, 0.0], 'MarkerFaceColor', [0.0, 1.0, 0.0]);
    dash.h_center = plot(dash.ax_cam, nan, nan, 'o', 'MarkerSize', 8, ...
        'MarkerEdgeColor', [1.0, 0.15, 0.15], 'MarkerFaceColor', [1.0, 0.15, 0.15]);

    dash.h_cam_caption = xlabel(dash.ax_cam, 'Waiting for camera...', ...
        'Color', [0.85 0.88 0.90], 'FontSize', 9.5);

    %% Top-Right: Live Telemetry Panel (exact match to sensor_dashboard.py fields)
    dash.ax_txt = axes('Parent', dash.fig, 'Units', 'normalized', ...
        'Position', [0.50, 0.43, 0.47, 0.48], 'Color', panel_bg, ...
        'XLim', [0 1], 'YLim', [0 1], 'XTick', [], 'YTick', [], 'Box', 'on', ...
        'XColor', [0.35 0.42 0.48], 'YColor', [0.35 0.42 0.48]);
    dash.h_title = text(0.03, 0.94, sprintf('TASK %d  |  LIVE SENSOR DASHBOARD', task), ...
        'Parent', dash.ax_txt, 'Color', [0.95 0.95 0.95], 'FontWeight', 'bold', ...
        'FontSize', 12, 'VerticalAlignment', 'top', 'Interpreter', 'none');
    dash.h_state = text(0.03, 0.85, 'State: Initializing...', ...
        'Parent', dash.ax_txt, 'Color', [0.39 0.86 0.49], 'FontWeight', 'bold', ...
        'FontSize', 10.5, 'VerticalAlignment', 'top', 'Interpreter', 'none');
    dash.h_telemetry = text(0.03, 0.76, '', ...
        'Parent', dash.ax_txt, 'Color', [0.88 0.90 0.92], 'FontName', 'FixedWidth', ...
        'FontSize', 9.5, 'VerticalAlignment', 'top', 'Interpreter', 'none');

    %% Bottom: Top-Down 2D Track & Robot Animation (Gazebo World View)
    dash.ax_map = axes('Parent', dash.fig, 'Units', 'normalized', ...
        'Position', [0.05, 0.08, 0.92, 0.29], 'Color', [0.70 0.70 0.70]);
    hold(dash.ax_map, 'on');
    grid(dash.ax_map, 'on');
    set(dash.ax_map, 'GridColor', [0.55 0.55 0.55], 'XColor', [0.85 0.85 0.85], 'YColor', [0.85 0.85 0.85]);

    % Draw black tape strips
    ht = 0.5 * params.world.tape_width;
    for i = 1:numel(params.world.tape_y)
        yt = params.world.tape_y(i);
        rectangle('Parent', dash.ax_map, 'Position', [0, yt - ht, 10.0, params.world.tape_width], ...
            'FaceColor', [0.05 0.05 0.05], 'EdgeColor', 'none');
    end

    % Draw lane center dashed guides
    plot(dash.ax_map, [0 10], [0 0], '--', 'Color', [0.35 0.55 0.35], 'LineWidth', 0.9);
    if task == 2
        plot(dash.ax_map, [0 10], [0.4 0.4], '--', 'Color', [0.35 0.55 0.35], 'LineWidth', 0.9);
    end
    % Draw finish line at x = 10 m
    plot(dash.ax_map, [10 10], [-0.45 0.85], ':', 'Color', [0.85 0.1 0.1], 'LineWidth', 1.8);

    % Draw obstacles (Task 2)
    for k = 1:numel(params.world.obstacles)
        obs = params.world.obstacles(k);
        rectangle('Parent', dash.ax_map, 'Position', ...
            [obs.center(1) - 0.5*obs.size(1), obs.center(2) - 0.5*obs.size(2), obs.size(1), obs.size(2)], ...
            'FaceColor', double(obs.rgb)/255, 'EdgeColor', [0.3 0.18 0.05], 'LineWidth', 1.2);
    end

    % Dynamic artists: trajectory, ultrasonic rays, robot body & wheels
    dash.h_traj = plot(dash.ax_map, nan, nan, '-', 'Color', [0.05 0.35 0.95], 'LineWidth', 1.8);
    dash.h_rays = gobjects(params.front.samples, 1);
    if task == 2
        for i = 1:params.front.samples
            dash.h_rays(i) = plot(dash.ax_map, nan, nan, '-', 'Color', [1.0 0.45 0.05], 'LineWidth', 0.9);
        end
    end
    dash.h_body = patch('Parent', dash.ax_map, 'XData', nan(1, 5), 'YData', nan(1, 5), ...
        'FaceColor', [0.12 0.15 0.20], 'EdgeColor', [0.95 0.95 0.95], 'LineWidth', 1.0);
    dash.h_lw = patch('Parent', dash.ax_map, 'XData', nan(1, 4), 'YData', nan(1, 4), ...
        'FaceColor', [0.25 0.80 0.35], 'EdgeColor', [0.05 0.2 0.05], 'LineWidth', 0.8);
    dash.h_rw = patch('Parent', dash.ax_map, 'XData', nan(1, 4), 'YData', nan(1, 4), ...
        'FaceColor', [0.25 0.80 0.35], 'EdgeColor', [0.05 0.2 0.05], 'LineWidth', 0.8);

    xlim(dash.ax_map, [-0.2, 10.7]);
    if task == 1
        ylim(dash.ax_map, [-0.45, 0.45]);
    else
        ylim(dash.ax_map, [-0.40, 0.80]);
    end
    xlabel(dash.ax_map, 'World X [m]', 'Color', [0.9 0.9 0.9]);
    ylabel(dash.ax_map, 'World Y [m]', 'Color', [0.9 0.9 0.9]);
    title(dash.ax_map, 'TOP-DOWN 2D WORLD VIEW (Robot Chassis, Wheels, Tapes, Obstacles, Trajectory)', ...
        'Color', [0.92 0.92 0.92], 'FontWeight', 'bold', 'FontSize', 10);
end
