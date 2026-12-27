function res = run_task2(varargin)
%RUN_TASK2 Fast MATLAB simulation of MCT443s Task 2 (Obstacle Avoidance
%with Lane Switching), matching `ros2 launch autonomous_lane task2.launch.py`.
%
%   Usage:
%     res = run_task2()                      % Fast run + 1 clean summary figure
%     res = run_task2('LiveDashboard', true) % Watch live animation at 0.5x speed
%     res = run_task2('LiveDashboard', true, 'PlaybackSpeed', 1.0) % 1x real time
%     res = run_task2('WheelSlipYaw', 0.02)  % Test wheel-slip odometry drift

    root = fileparts(mfilename('fullpath'));
    addpath(genpath(root));

    p = inputParser;
    addParameter(p, 'LiveDashboard', false, @islogical);
    addParameter(p, 'PlaybackSpeed', 0.5, @(x) isnumeric(x) && x >= 0);
    addParameter(p, 'RealtimePace', false, @islogical);
    addParameter(p, 'PlotResults', true, @islogical);
    addParameter(p, 'InitialY', 0.0, @isnumeric);
    addParameter(p, 'InitialYawDeg', 0.0, @isnumeric);
    addParameter(p, 'WheelSlipYaw', 0.0, @isnumeric);
    addParameter(p, 'SaveDir', '', @ischar);
    parse(p, varargin{:});
    opts = p.Results;

    ov = struct();
    ov.initial_y = opts.InitialY;
    ov.initial_theta = deg2rad(opts.InitialYawDeg);
    ov.wheel_slip_yaw = opts.WheelSlipYaw;

    res = simulate_autonomous_car(2, ...
        'Overrides', ov, ...
        'LiveDashboard', opts.LiveDashboard, ...
        'PlaybackSpeed', opts.PlaybackSpeed, ...
        'RealtimePace', opts.RealtimePace, ...
        'Verbose', true);

    if opts.PlotResults && ~opts.LiveDashboard
        plot_results(res, 'SaveDir', opts.SaveDir, 'Prefix', 'task2');
    end
end
