function results = run_all_benchmarks(save_figures)
%RUN_ALL_BENCHMARKS Runs Task 1 and Task 2, prints a compact comparison
%table against ROS 2 / Gazebo reference runs, and opens ONLY 2 figures
%(1 for Task 1, 1 for Task 2).
%
%   Usage:
%     results = run_all_benchmarks()       % 2 summary figures only
%     results = run_all_benchmarks(true)   % also saves PNGs into results/

    if nargin < 1
        save_figures = false;
    end

    root = fileparts(mfilename('fullpath'));
    addpath(genpath(root));

    save_dir = '';
    if save_figures
        save_dir = fullfile(root, 'results');
        if ~exist(save_dir, 'dir')
            mkdir(save_dir);
        end
    end

    r1 = simulate_autonomous_car(1, 'LiveDashboard', false, 'Verbose', false);
    r2 = simulate_autonomous_car(2, 'LiveDashboard', false, 'Verbose', false);

    fprintf('\n=========================================================================================\n');
    fprintf('  MCT443s MATLAB vs ROS 2 / GAZEBO SUMMARY\n');
    fprintf('=========================================================================================\n');
    fprintf('%-22s | %4s | %8s | %8s | %8s | %8s | %7s\n', ...
        'Task', 'Done', 'Cross(s)', 'Total(s)', 'ROS2 Ref', 'TapeClr', 'ObsClr');
    fprintf('-----------------------------------------------------------------------------------------\n');
    print_row('Task 1 (Lane Follow)', r1);
    print_row('Task 2 (Obstacle Adv)', r2);
    fprintf('=========================================================================================\n\n');

    plot_results(r1, 'SaveDir', save_dir, 'Prefix', 'task1');
    plot_results(r2, 'SaveDir', save_dir, 'Prefix', 'task2');

    if ~isempty(save_dir)
        fprintf('Saved 2 summary figures to: %s\n', save_dir);
    end

    results = struct('task1', r1, 'task2', r2);
end

function print_row(label, res)
    m = res.metrics;
    if m.completed, dn = 'PASS'; else, dn = 'FAIL'; end
    if isinf(m.min_obstacle_clearance)
        obs_str = '   N/A ';
    else
        obs_str = sprintf('%5.2fcm', 100 * m.min_obstacle_clearance);
    end
    fprintf('%-22s | %4s | %8.2f | %8.2f | %6.1f s | %6.2fcm | %7s\n', ...
        label, dn, m.crossing_time_true, m.run_duration_sim, ...
        m.ros2_ref_duration, 100 * m.min_outer_tape_clearance, obs_str);
end
