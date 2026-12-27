function res = run_task1(varargin)
%RUN_TASK1 Fast MATLAB simulation of MCT443s Task 1 (Lane Following),
%matching `ros2 launch autonomous_lane task1.launch.py`.
%
%   Usage:
%     res = run_task1()                      % Fast run + 1 clean summary figure
%     res = run_task1('LiveDashboard', true) % Watch live animation at 0.5x speed
%     res = run_task1('LiveDashboard', true, 'PlaybackSpeed', 1.0) % 1x real time
%     res = run_task1('ImuGain', 0.0)        % Camera-only baseline

    root = fileparts(mfilename('fullpath'));
    addpath(genpath(root));

    p = inputParser;
    addParameter(p, 'LiveDashboard', false, @islogical);
    addParameter(p, 'PlaybackSpeed', 0.5, @(x) isnumeric(x) && x >= 0);
    addParameter(p, 'RealtimePace', false, @islogical);
    addParameter(p, 'PlotResults', true, @islogical);
    addParameter(p, 'ImuGain', 0.65, @isnumeric);
    addParameter(p, 'InitialY', 0.0, @isnumeric);
    addParameter(p, 'InitialYawDeg', 0.0, @isnumeric);
    addParameter(p, 'SaveDir', '', @ischar);
    parse(p, varargin{:});
    opts = p.Results;

    ov = struct();
    ov.task1_imu_gain = opts.ImuGain;
    ov.initial_y = opts.InitialY;
    ov.initial_theta = deg2rad(opts.InitialYawDeg);

    res = simulate_autonomous_car(1, ...
        'Overrides', ov, ...
        'LiveDashboard', opts.LiveDashboard, ...
        'PlaybackSpeed', opts.PlaybackSpeed, ...
        'RealtimePace', opts.RealtimePace, ...
        'Verbose', true);

    if opts.PlotResults && ~opts.LiveDashboard
        plot_results(res, 'SaveDir', opts.SaveDir, 'Prefix', 'task1');
    end
end
