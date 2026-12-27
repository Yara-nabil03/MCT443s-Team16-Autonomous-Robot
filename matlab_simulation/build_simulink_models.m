function build_simulink_models(run_after_build)
%BUILD_SIMULINK_MODELS Programmatically constructs, lays out, saves, and
%optionally runs both MCT443s Simulink models (.slx) matching the exact
%ROS 2 Jazzy / Gazebo Harmonic node architecture and sample rates:
%
%   1. simulink/task1_lane_following.slx
%      - DiffDrive_Robot_Plant (continuous ODE with rear-axle offset + encoder odom)
%      - IMU_Sensor_30Hz (30 Hz ZOH)
%      - Lane_Camera_Vision_10Hz (10 Hz pinhole scanline camera + vision.py detector)
%      - Wheel_Odometry_20Hz (20 Hz ZOH)
%      - Task1_BalancedRun_Controller_10Hz (10 Hz exact port of task1_race_sprint.py)
%
%   2. simulink/task2_obstacle_avoidance.slx
%      - DiffDrive_Robot_Plant (continuous ODE + encoder odom)
%      - IMU_Sensor_30Hz (30 Hz ZOH)
%      - Lane_Camera_Perception_10Hz (10 Hz -> /road/lane)
%      - Front_Ultrasonic_Perception_10Hz (10 Hz, 9 rays, |angle|<=0.07 -> /road/front)
%      - Wheel_Odometry_20Hz (20 Hz -> /odom)
%      - Task2_Avoid_Controller_20Hz (20 Hz exact port of task2_race.py)
%
%   Usage:
%     build_simulink_models()        % builds & saves both .slx models (fast, low RAM)
%     build_simulink_models(true)    % also runs both models and plots 1 figure each

    if nargin < 1
        run_after_build = false;
    end

    if ~license('test', 'Simulink')
        error('build_simulink_models:NoSimulink', ...
            'Simulink license is required to build .slx models. Use run_task1.m / run_task2.m for pure MATLAB simulation.');
    end

    root = fileparts(mfilename('fullpath'));
    addpath(genpath(root));
    sim_dir = fullfile(root, 'simulink');
    if ~exist(sim_dir, 'dir')
        mkdir(sim_dir);
    end

    m1_path = build_task1_model(sim_dir);
    m2_path = build_task2_model(sim_dir);

    fprintf('\nSuccessfully built Simulink models:\n  1) %s\n  2) %s\n', m1_path, m2_path);
    fprintf('\nTo open a model in Simulink (one at a time):\n');
    fprintf('  open_system(''%s'')\n', m1_path);
    fprintf('  open_system(''%s'')\n\n', m2_path);

    if run_after_build
        fprintf('Running Simulink Task 1 model...\n');
        load_system(m1_path);
        simOut1 = sim('task1_lane_following');
        close_system('task1_lane_following', 0);
        plot_simulink_summary(1, simOut1);

        fprintf('Running Simulink Task 2 model...\n');
        load_system(m2_path);
        simOut2 = sim('task2_obstacle_avoidance');
        close_system('task2_obstacle_avoidance', 0);
        plot_simulink_summary(2, simOut2);
    end
end

%% ========================================================================
%  TASK 1 SIMULINK MODEL BUILDER
%  ========================================================================
function slx_path = build_task1_model(sim_dir)
    mdl = 'task1_lane_following';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl);

    % Variable-step ode45 cleanly supports exact 10 Hz, 20 Hz, and 30 Hz rates
    set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode45', ...
        'StopTime', '25.0', 'MaxStep', '0.005', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
        'ReturnWorkspaceOutputs', 'on');

    % --- 1. Plant: DiffDrive Kinematics + Integrator + BaseLink Pose ---
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/DiffDrive_Kinematics'], ...
        'Position', [580, 120, 760, 240]);
    set_mf_script([mdl '/DiffDrive_Kinematics'], script_diffdrive_kinematics());

    % State vector: [x_A; y_A; theta; x_odom; y_odom; theta_odom]
    % Initial rear-axle center: x_A0 = 0.28 - 0.059031 = 0.220969
    add_block('simulink/Continuous/Integrator', [mdl '/Robot_State_Integrator'], ...
        'InitialCondition', '[0.28 - 0.059031; 0; 0; 0; 0; 0]', ...
        'Position', [820, 160, 865, 200]);

    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/State_To_Pose_And_Odom'], ...
        'Position', [920, 125, 1100, 235]);
    set_mf_script([mdl '/State_To_Pose_And_Odom'], script_state_unpack());

    % --- 2. Multi-Rate Sensor Blocks (30 Hz IMU, 20 Hz Odom, 10 Hz Camera) ---
    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/IMU_ZOH_30Hz'], ...
        'SampleTime', '1/30', 'Position', [880, 340, 920, 370]);
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_IMU_to_10Hz'], ...
        'Integrity', 'off', 'Deterministic', 'off', 'OutPortSampleTime', '0.1', ...
        'Position', [740, 340, 790, 370]);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Odom_ZOH_20Hz'], ...
        'SampleTime', '0.05', 'Position', [880, 420, 920, 450]);
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_Odom_to_10Hz'], ...
        'Integrity', 'off', 'Deterministic', 'off', 'OutPortSampleTime', '0.1', ...
        'Position', [740, 420, 790, 450]);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Cam_ZOH_10Hz'], ...
        'SampleTime', '0.1', 'Position', [880, 500, 920, 530]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Lane_Camera_Vision_10Hz'], ...
        'Position', [580, 485, 790, 555]);
    set_mf_script([mdl '/Lane_Camera_Vision_10Hz'], script_camera_vision(1));

    % --- 3. Task 1 Controller (10 Hz, task1_race_sprint.py) ---
    add_block('simulink/Sources/Digital Clock', [mdl '/Sim_Clock_10Hz'], ...
        'SampleTime', '0.1', 'Position', [100, 125, 155, 155]);

    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Task1_BalancedRun_Controller_10Hz'], ...
        'Position', [220, 120, 460, 310]);
    set_mf_script([mdl '/Task1_BalancedRun_Controller_10Hz'], script_task1_controller());

    % --- 4. Stop Block, Scopes & Workspace Loggers ---
    add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop_When_Done'], ...
        'Position', [510, 290, 555, 320]);

    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Pose'], ...
        'VariableName', 'sim_pose', 'SaveFormat', 'Timeseries', 'Position', [1170, 130, 1250, 160]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Odom'], ...
        'VariableName', 'sim_odom', 'SaveFormat', 'Timeseries', 'Position', [1170, 195, 1250, 225]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Cmd'], ...
        'VariableName', 'sim_cmd', 'SaveFormat', 'Timeseries', 'Position', [510, 60, 590, 90]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_LaneErr'], ...
        'VariableName', 'sim_lane_err', 'SaveFormat', 'Timeseries', 'Position', [420, 520, 500, 550]);
    add_block('simulink/Signal Routing/Mux', [mdl '/Mux_Cmd'], ...
        'Inputs', '2', 'Position', [485, 55, 492, 95]);
    add_block('simulink/Sinks/Scope', [mdl '/Scope_Pose'], ...
        'Position', [1185, 70, 1225, 105]);

    % --- 5. Wiring ---
    add_line(mdl, 'Sim_Clock_10Hz/1', 'Task1_BalancedRun_Controller_10Hz/1', 'autorouting', 'on');
    add_line(mdl, 'RT_Odom_to_10Hz/1', 'Task1_BalancedRun_Controller_10Hz/2', 'autorouting', 'on');
    add_line(mdl, 'RT_IMU_to_10Hz/1', 'Task1_BalancedRun_Controller_10Hz/3', 'autorouting', 'on');
    add_line(mdl, 'Lane_Camera_Vision_10Hz/1', 'Task1_BalancedRun_Controller_10Hz/4', 'autorouting', 'on');
    add_line(mdl, 'Lane_Camera_Vision_10Hz/2', 'Task1_BalancedRun_Controller_10Hz/5', 'autorouting', 'on');

    add_line(mdl, 'Task1_BalancedRun_Controller_10Hz/1', 'DiffDrive_Kinematics/1', 'autorouting', 'on');
    add_line(mdl, 'Task1_BalancedRun_Controller_10Hz/2', 'DiffDrive_Kinematics/2', 'autorouting', 'on');
    add_line(mdl, 'Robot_State_Integrator/1', 'DiffDrive_Kinematics/3', 'autorouting', 'on');
    add_line(mdl, 'DiffDrive_Kinematics/1', 'Robot_State_Integrator/1', 'autorouting', 'on');
    add_line(mdl, 'Robot_State_Integrator/1', 'State_To_Pose_And_Odom/1', 'autorouting', 'on');

    % Sensor taps
    add_line(mdl, 'State_To_Pose_And_Odom/3', 'IMU_ZOH_30Hz/1', 'autorouting', 'on');
    add_line(mdl, 'IMU_ZOH_30Hz/1', 'RT_IMU_to_10Hz/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/2', 'Odom_ZOH_20Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Odom_ZOH_20Hz/1', 'RT_Odom_to_10Hz/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/1', 'Cam_ZOH_10Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Cam_ZOH_10Hz/1', 'Lane_Camera_Vision_10Hz/1', 'autorouting', 'on');

    % Outputs & Stop
    add_line(mdl, 'Task1_BalancedRun_Controller_10Hz/3', 'Stop_When_Done/1', 'autorouting', 'on');
    add_line(mdl, 'Task1_BalancedRun_Controller_10Hz/1', 'Mux_Cmd/1', 'autorouting', 'on');
    add_line(mdl, 'Task1_BalancedRun_Controller_10Hz/2', 'Mux_Cmd/2', 'autorouting', 'on');
    add_line(mdl, 'Mux_Cmd/1', 'Log_Cmd/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/1', 'Log_Pose/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/1', 'Scope_Pose/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/2', 'Log_Odom/1', 'autorouting', 'on');
    add_line(mdl, 'Lane_Camera_Vision_10Hz/1', 'Log_LaneErr/1', 'autorouting', 'on');

    slx_path = fullfile(sim_dir, [mdl '.slx']);
    save_system(mdl, slx_path);
    close_system(mdl, 0);
end

%% ========================================================================
%  TASK 2 SIMULINK MODEL BUILDER
%  ========================================================================
function slx_path = build_task2_model(sim_dir)
    mdl = 'task2_obstacle_avoidance';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl);

    set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode45', ...
        'StopTime', '25.0', 'MaxStep', '0.005', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
        'ReturnWorkspaceOutputs', 'on');

    % --- 1. Plant ---
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/DiffDrive_Kinematics'], ...
        'Position', [620, 120, 800, 240]);
    set_mf_script([mdl '/DiffDrive_Kinematics'], script_diffdrive_kinematics());

    add_block('simulink/Continuous/Integrator', [mdl '/Robot_State_Integrator'], ...
        'InitialCondition', '[0.28 - 0.059031; 0; 0; 0; 0; 0]', ...
        'Position', [860, 160, 905, 200]);

    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/State_To_Pose_And_Odom'], ...
        'Position', [960, 125, 1140, 235]);
    set_mf_script([mdl '/State_To_Pose_And_Odom'], script_state_unpack());

    % --- 2. Multi-Rate Sensors (30 Hz IMU, 20 Hz Odom, 10 Hz Cam & Front Ray) ---
    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/IMU_ZOH_30Hz'], ...
        'SampleTime', '1/30', 'Position', [920, 340, 960, 370]);
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_IMU_to_20Hz'], ...
        'Integrity', 'off', 'Deterministic', 'off', 'OutPortSampleTime', '0.05', ...
        'Position', [770, 340, 820, 370]);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Odom_ZOH_20Hz'], ...
        'SampleTime', '0.05', 'Position', [920, 415, 960, 445]);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Cam_ZOH_10Hz'], ...
        'SampleTime', '0.1', 'Position', [920, 495, 960, 525]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Lane_Camera_Perception_10Hz'], ...
        'Position', [650, 480, 860, 550]);
    set_mf_script([mdl '/Lane_Camera_Perception_10Hz'], script_camera_vision(2));
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_LaneErr_to_20Hz'], ...
        'Integrity', 'off', 'Deterministic', 'off', 'OutPortSampleTime', '0.05', ...
        'Position', [540, 485, 590, 510]);
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_LaneValid_to_20Hz'], ...
        'Integrity', 'off', 'Deterministic', 'off', 'OutPortSampleTime', '0.05', ...
        'Position', [540, 525, 590, 550]);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Scan_ZOH_10Hz'], ...
        'SampleTime', '0.1', 'Position', [920, 590, 960, 620]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Front_Ultrasonic_Perception_10Hz'], ...
        'Position', [650, 575, 860, 640]);
    set_mf_script([mdl '/Front_Ultrasonic_Perception_10Hz'], script_front_ultrasonic());
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_FrontDist_to_20Hz'], ...
        'Integrity', 'off', 'Deterministic', 'off', 'OutPortSampleTime', '0.05', ...
        'Position', [540, 592, 590, 622]);

    add_block('simulink/Sources/Digital Clock', [mdl '/Scan_Clock_10Hz'], ...
        'SampleTime', '0.1', 'Position', [650, 665, 705, 695]);
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_ScanClock_to_20Hz'], ...
        'Integrity', 'off', 'Deterministic', 'off', 'OutPortSampleTime', '0.05', ...
        'Position', [540, 665, 590, 695]);

    % --- 3. Task 2 Controller (20 Hz odom-driven, task2_race.py) ---
    add_block('simulink/Sources/Digital Clock', [mdl '/Odom_Clock_20Hz'], ...
        'SampleTime', '0.05', 'Position', [90, 125, 145, 155]);

    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Task2_Avoid_Controller_20Hz'], ...
        'Position', [220, 115, 480, 345]);
    set_mf_script([mdl '/Task2_Avoid_Controller_20Hz'], script_task2_controller());

    % --- 4. Stop Block, Scopes & Workspace Loggers ---
    add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop_When_Done'], ...
        'Position', [535, 310, 580, 340]);

    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Pose'], ...
        'VariableName', 'sim_pose', 'SaveFormat', 'Timeseries', 'Position', [1210, 130, 1290, 160]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Odom'], ...
        'VariableName', 'sim_odom', 'SaveFormat', 'Timeseries', 'Position', [1210, 195, 1290, 225]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Cmd'], ...
        'VariableName', 'sim_cmd', 'SaveFormat', 'Timeseries', 'Position', [535, 55, 615, 85]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_FrontDist'], ...
        'VariableName', 'sim_front_dist', 'SaveFormat', 'Timeseries', 'Position', [420, 615, 500, 645]);
    add_block('simulink/Signal Routing/Mux', [mdl '/Mux_Cmd'], ...
        'Inputs', '2', 'Position', [510, 50, 517, 90]);
    add_block('simulink/Sinks/Scope', [mdl '/Scope_Pose'], ...
        'Position', [1225, 70, 1265, 105]);

    % --- 5. Wiring ---
    add_line(mdl, 'Odom_Clock_20Hz/1', 'Task2_Avoid_Controller_20Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Odom_ZOH_20Hz/1', 'Task2_Avoid_Controller_20Hz/2', 'autorouting', 'on');
    add_line(mdl, 'RT_IMU_to_20Hz/1', 'Task2_Avoid_Controller_20Hz/3', 'autorouting', 'on');
    add_line(mdl, 'RT_LaneErr_to_20Hz/1', 'Task2_Avoid_Controller_20Hz/4', 'autorouting', 'on');
    add_line(mdl, 'RT_LaneValid_to_20Hz/1', 'Task2_Avoid_Controller_20Hz/5', 'autorouting', 'on');
    add_line(mdl, 'RT_FrontDist_to_20Hz/1', 'Task2_Avoid_Controller_20Hz/6', 'autorouting', 'on');
    add_line(mdl, 'RT_ScanClock_to_20Hz/1', 'Task2_Avoid_Controller_20Hz/7', 'autorouting', 'on');

    add_line(mdl, 'Task2_Avoid_Controller_20Hz/1', 'DiffDrive_Kinematics/1', 'autorouting', 'on');
    add_line(mdl, 'Task2_Avoid_Controller_20Hz/2', 'DiffDrive_Kinematics/2', 'autorouting', 'on');
    add_line(mdl, 'Robot_State_Integrator/1', 'DiffDrive_Kinematics/3', 'autorouting', 'on');
    add_line(mdl, 'DiffDrive_Kinematics/1', 'Robot_State_Integrator/1', 'autorouting', 'on');
    add_line(mdl, 'Robot_State_Integrator/1', 'State_To_Pose_And_Odom/1', 'autorouting', 'on');

    % Sensor taps
    add_line(mdl, 'State_To_Pose_And_Odom/3', 'IMU_ZOH_30Hz/1', 'autorouting', 'on');
    add_line(mdl, 'IMU_ZOH_30Hz/1', 'RT_IMU_to_20Hz/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/2', 'Odom_ZOH_20Hz/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/1', 'Cam_ZOH_10Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Cam_ZOH_10Hz/1', 'Lane_Camera_Perception_10Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Lane_Camera_Perception_10Hz/1', 'RT_LaneErr_to_20Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Lane_Camera_Perception_10Hz/2', 'RT_LaneValid_to_20Hz/1', 'autorouting', 'on');

    add_line(mdl, 'State_To_Pose_And_Odom/1', 'Scan_ZOH_10Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Scan_ZOH_10Hz/1', 'Front_Ultrasonic_Perception_10Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Front_Ultrasonic_Perception_10Hz/1', 'RT_FrontDist_to_20Hz/1', 'autorouting', 'on');
    add_line(mdl, 'Scan_Clock_10Hz/1', 'RT_ScanClock_to_20Hz/1', 'autorouting', 'on');

    % Outputs & Stop
    add_line(mdl, 'Task2_Avoid_Controller_20Hz/3', 'Stop_When_Done/1', 'autorouting', 'on');
    add_line(mdl, 'Task2_Avoid_Controller_20Hz/1', 'Mux_Cmd/1', 'autorouting', 'on');
    add_line(mdl, 'Task2_Avoid_Controller_20Hz/2', 'Mux_Cmd/2', 'autorouting', 'on');
    add_line(mdl, 'Mux_Cmd/1', 'Log_Cmd/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/1', 'Log_Pose/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/1', 'Scope_Pose/1', 'autorouting', 'on');
    add_line(mdl, 'State_To_Pose_And_Odom/2', 'Log_Odom/1', 'autorouting', 'on');
    add_line(mdl, 'RT_FrontDist_to_20Hz/1', 'Log_FrontDist/1', 'autorouting', 'on');

    slx_path = fullfile(sim_dir, [mdl '.slx']);
    save_system(mdl, slx_path);
    close_system(mdl, 0);
end

%% ========================================================================
%  EMBEDDED MATLAB FUNCTION BLOCK SCRIPTS (100% Simulink-Codegen Safe)
%  ========================================================================
function set_mf_script(block_path, script_text)
    sf = sfroot();
    chart = sf.find('-isa', 'Stateflow.EMChart', 'Path', block_path);
    if isempty(chart)
        error('Could not locate Stateflow.EMChart for %s', block_path);
    end
    chart.Script = script_text;
end

function s = script_diffdrive_kinematics()
s = strjoin({
'function state_dot = DiffDrive_Kinematics(v_cmd, w_cmd, state)'
'% Differential-drive kinematics (L=0.203 m, R=0.034 m) + encoder odom.'
'% State = [x_A; y_A; theta; x_odom; y_odom; theta_odom]'
'L = 0.203;'
'R = 0.034;'
'wL = (v_cmd - 0.5 * L * w_cmd) / R;'
'wR = (v_cmd + 0.5 * L * w_cmd) / R;'
'v = 0.5 * R * (wL + wR);'
'w = (R / L) * (wR - wL);'
'theta = state(3);'
'theta_o = state(6);'
'state_dot = [v * cos(theta); v * sin(theta); w; v * cos(theta_o); v * sin(theta_o); w];'
'end'
}, newline);
end

function s = script_state_unpack()
s = strjoin({
'function [pose, odom, imu_yaw] = State_To_Pose_And_Odom(state)'
'% Converts rear-axle state to base_link world pose (+0.059031 m offset).'
'd_axle = 0.059031;'
'theta = atan2(sin(state(3)), cos(state(3)));'
'xb = state(1) + d_axle * cos(theta);'
'yb = state(2) + d_axle * sin(theta);'
'pose = [xb; yb; theta];'
'odom = [state(4); state(5); atan2(sin(state(6)), cos(state(6)))];'
'imu_yaw = theta;'
'end'
}, newline);
end

function s = script_camera_vision(task)
if task == 1
    tape_line = 'tape_y = [-0.20, 0.20]; n_tapes = 2; has_obs = false;';
else
    tape_line = 'tape_y = [-0.20, 0.20, 0.60]; n_tapes = 3; has_obs = true;';
end
s = strjoin({
'function [lane_error, image_valid] = Lane_Camera_Vision(pose)'
'% Exact pinhole scanline renderer (W=240, H=180, hfov=1.2, row=153) + vision.py detector.'
'x = pose(1); y = pose(2); theta = pose(3);'
'W = 240; H = 180; hfov = 1.2;'
'fx = (W / 2) / tan(hfov / 2);'
'cx = (W - 1) / 2; cy = (H - 1) / 2;'
'row0 = floor(0.85 * H);'
'ct = cos(theta); st = sin(theta);'
'x_c = x + ct * 0.11287 - st * (-0.0013281);'
'y_c = y + st * 0.11287 + ct * (-0.0013281);'
'z_c = 0.115 + 0.13387;'
tape_line
'dark = false(1, W);'
'dz_b = -(row0 - cy) / fx;'
's_g = -z_c / dz_b;'
'for idx = 1:W'
'    u0 = idx - 1;'
'    dy_b = -(u0 - cx) / fx;'
'    is_dark = false;'
'    if s_g >= 0.03 && s_g <= 10.0'
'        Xw = x_c + ct * s_g - st * (s_g * dy_b);'
'        Yw = y_c + st * s_g + ct * (s_g * dy_b);'
'        if Xw >= 0.0 && Xw <= 10.0'
'            for k = 1:n_tapes'
'                if abs(Yw - tape_y(k)) <= 0.009'
'                    is_dark = true;'
'                end'
'            end'
'        end'
'        % Check if cardboard obstacle (bright brown) occludes the tape pixel'
'        if has_obs && is_dark'
'            rx = ct - st * dy_b; ry = st + ct * dy_b; rz = dz_b;'
'            obs_c = [4.0, 0.0, 0.13; 8.0, 0.4, 0.13];'
'            for m = 1:2'
'                ox1 = obs_c(m,1)-0.11; ox2 = obs_c(m,1)+0.11;'
'                oy1 = obs_c(m,2)-0.09; oy2 = obs_c(m,2)+0.09;'
'                oz1 = 0.0; oz2 = 0.26;'
'                tx1 = -inf; tx2 = inf;'
'                if abs(rx) > 1e-12, a1=(ox1-x_c)/rx; a2=(ox2-x_c)/rx; tx1=min(a1,a2); tx2=max(a1,a2);'
'                elseif x_c < ox1 || x_c > ox2, tx1 = inf; tx2 = -inf; end'
'                ty1 = -inf; ty2 = inf;'
'                if abs(ry) > 1e-12, a1=(oy1-y_c)/ry; a2=(oy2-y_c)/ry; ty1=min(a1,a2); ty2=max(a1,a2);'
'                elseif y_c < oy1 || y_c > oy2, ty1 = inf; ty2 = -inf; end'
'                a1=(oz1-z_c)/rz; a2=(oz2-z_c)/rz; tz1=min(a1,a2); tz2=max(a1,a2);'
'                te = max(max(tx1, ty1), tz1); tx = min(min(tx2, ty2), tz2);'
'                if tx >= max(te, 0.03) && te >= 0.03 && te < s_g'
'                    is_dark = false;'
'                end'
'            end'
'        end'
'    end'
'    dark(idx) = is_dark;'
'end'
'lane_error = nan; image_valid = 0.0;'
'if sum(dark) > 0.45 * W, return; end'
'centers = zeros(1, W); n_c = 0; a = -1;'
'for idx = 1:(W + 1)'
'    x0 = idx - 1;'
'    on = false;'
'    if idx <= W, on = dark(idx); end'
'    if on && a < 0, a = x0; end'
'    if ~on && a >= 0'
'        rlen = x0 - a;'
'        if a > 0 && x0 < W && rlen >= 1 && rlen <= 0.1 * W'
'            n_c = n_c + 1;'
'            centers(n_c) = (a + x0 - 1) / 2.0;'
'        end'
'        a = -1;'
'    end'
'end'
'mid = (W - 1) / 2.0;'
'image_valid = 1.0;'
'for i = 1:(n_c - 1)'
'    ca = centers(i); cb = centers(i + 1);'
'    if ca < mid && mid < cb && (cb - ca) > 0.15 * W && (cb - ca) < 0.95 * W'
'        lane_error = ((ca + cb) / 2.0 - mid) * 320.0 / W;'
'        break;'
'    end'
'end'
'end'
}, newline);
end

function s = script_front_ultrasonic()
s = strjoin({
'function front_dist = Front_Ultrasonic_Perception(pose)'
'% Exact 9-ray GPU-lidar ultrasonic proxy + perception.py |angle|<=0.07 filter.'
'x = pose(1); y = pose(2); theta = pose(3);'
'ct = cos(theta); st = sin(theta);'
'xs = x + ct * 0.1399 - st * 0.0022119;'
'ys = y + st * 0.1399 + ct * 0.0022119;'
'obs_c = [4.0, 0.0; 8.0, 0.4];'
'min_valid = inf; any_valid = false; any_inf = false;'
'for i = 0:8'
'    ang = -0.13 + i * 0.0325;'
'    if abs(ang) > 0.07, continue; end'
'    phi = theta + ang;'
'    dx = cos(phi); dy = sin(phi);'
'    best = inf;'
'    for k = 1:2'
'        ox1 = obs_c(k,1)-0.11; ox2 = obs_c(k,1)+0.11;'
'        oy1 = obs_c(k,2)-0.09; oy2 = obs_c(k,2)+0.09;'
'        tx1 = -inf; tx2 = inf;'
'        if abs(dx) > 1e-12, a1=(ox1-xs)/dx; a2=(ox2-xs)/dx; tx1=min(a1,a2); tx2=max(a1,a2);'
'        elseif xs < ox1 || xs > ox2, tx1 = inf; tx2 = -inf; end'
'        ty1 = -inf; ty2 = inf;'
'        if abs(dy) > 1e-12, a1=(oy1-ys)/dy; a2=(oy2-ys)/dy; ty1=min(a1,a2); ty2=max(a1,a2);'
'        elseif ys < oy1 || ys > oy2, ty1 = inf; ty2 = -inf; end'
'        te = max(tx1, ty1); tx = min(tx2, ty2);'
'        if tx >= max(te, 0.0)'
'            d_hit = max(0.0, te);'
'            if d_hit < best, best = d_hit; end'
'        end'
'    end'
'    if best >= 0.05 && best <= 3.0'
'        any_valid = true;'
'        if best < min_valid, min_valid = best; end'
'    elseif best > 3.0'
'        any_inf = true;'
'    end'
'end'
'if any_valid, front_dist = min_valid;'
'elseif any_inf, front_dist = inf;'
'else, front_dist = nan; end'
'end'
}, newline);
end

function s = script_task1_controller()
s = strjoin({
'function [v_cmd, w_cmd, done_out] = Task1_BalancedRun_Controller(t, odom, heading, lane_error, image_valid)'
'% Exact Simulink port of control/task1_race_sprint.py (10 Hz).'
'persistent init_done odom_start start_heading prev_tick speed finish_stretch finish_speed braking done'
'if isempty(init_done)'
'    init_done = true;'
'    odom_start = odom(1);'
'    start_heading = heading;'
'    prev_tick = t;'
'    speed = 0.0;'
'    finish_stretch = false;'
'    finish_speed = nan;'
'    braking = false;'
'    done = false;'
'    v_cmd = 0.0; w_cmd = 0.0; done_out = 0.0;'
'    return;'
'end'
'TOP_SPEED = 0.80; ACCEL = 0.50; LAUNCH_ACCEL = 0.50; IMU_GAIN = 0.65;'
'x_est = 0.28 + odom(1) - odom_start;'
'dt = max(0.0, min(0.2, t - prev_tick));'
'prev_tick = t;'
'target = 0.0; w_cmd = 0.0;'
'if done'
'    v_cmd = 0.0; w_cmd = 0.0; done_out = 1.0; return;'
'end'
'if x_est >= 10.15 || braking'
'    braking = true;'
'    target = max(0.0, speed - 3.8 * dt);'
'    done = (target == 0.0);'
'elseif ~finish_stretch && image_valid < 0.5'
'    target = 0.0;'
'elseif finish_stretch || (x_est >= 8.9 && isnan(lane_error))'
'    finish_stretch = true;'
'    ang = start_heading - heading;'
'    w_cmd = max(-0.25, min(0.25, 1.5 * atan2(sin(ang), cos(ang))));'
'    if isnan(finish_speed), finish_speed = min(TOP_SPEED, max(speed, 0.65)); end'
'    target = finish_speed;'
'elseif isnan(lane_error)'
'    target = 0.0;'
'else'
'    err_abs = abs(lane_error);'
'    target = max(0.20, 1.50 - 0.20 * max(0.0, err_abs - 2.0));'
'    boost = min(1.0, max(0.0, (3.0 - err_abs) / 2.0));'
'    target = min(TOP_SPEED, target + max(0.0, TOP_SPEED - 1.50) * boost);'
'    if err_abs > 6.0'
'        target = 0.08;'
'        if lane_error > 0, w_cmd = -0.35; else, w_cmd = 0.35; end'
'    elseif err_abs > 1.0'
'        w_cmd = -0.006 * lane_error;'
'    end'
'    cam_turn = w_cmd;'
'    ang = start_heading - heading;'
'    imu_turn = max(-0.15, min(0.15, IMU_GAIN * atan2(sin(ang), cos(ang))));'
'    w_cmd = max(-0.35, min(0.35, cam_turn + imu_turn));'
'end'
'if target == 0.0'
'    speed = 0.0;'
'elseif target > speed'
'    if speed < 0.3, acc = min(LAUNCH_ACCEL, ACCEL); else, acc = ACCEL; end'
'    speed = min(target, speed + acc * dt);'
'else'
'    if braking, dec = 3.8; else, dec = 1.0; end'
'    speed = max(target, speed - dec * dt);'
'end'
'v_cmd = speed;'
'if done, done_out = 1.0; else, done_out = 0.0; end'
'end'
}, newline);
end

function s = script_task2_controller()
s = strjoin({
'function [v_cmd, w_cmd, done_out] = Task2_Avoid_Controller(t, odom, theta, lane_error, image_ok, front_dist, scan_t)'
'% Exact Simulink port of control/task2_race.py (20 Hz odom, 10 Hz scan hits).'
'persistent init_done ox oy oa last_t prev_scan_t speed switches changing x0 y0 goal rearm hits done'
'if isempty(init_done)'
'    init_done = true;'
'    ox = odom(1); oy = odom(2); oa = odom(3);'
'    last_t = t; prev_scan_t = scan_t;'
'    speed = 0.0; switches = 0; changing = false;'
'    x0 = 0.28; y0 = 0.0; goal = 0.0; rearm = -inf; hits = 0; done = false;'
'    v_cmd = 0.0; w_cmd = 0.0; done_out = 0.0;'
'    return;'
'end'
'if done'
'    v_cmd = 0.0; w_cmd = 0.0; done_out = 1.0; return;'
'end'
'% Update hits strictly on new 10 Hz front scan timestamps'
'if scan_t > prev_scan_t + 1e-9'
'    prev_scan_t = scan_t;'
'    if front_dist >= 0.05 && front_dist <= 1.75'
'        hits = hits + 1;'
'    else'
'        hits = 0;'
'    end'
'end'
'dx = odom(1) - ox; dy = odom(2) - oy;'
'x = 0.28 + cos(oa) * dx + sin(oa) * dy;'
'y = -sin(oa) * dx + cos(oa) * dy;'
'dt = max(0.0, min(0.2, t - last_t));'
'last_t = t;'
'target = 0.0; turn = 0.0; is_braking = false;'
'if image_ok >= 0.5 && ~isnan(front_dist)'
'    if front_dist < 0.24'
'        target = 0.0; turn = 0.0;'
'    else'
'        if switches < 2 && ~changing && x > rearm && hits >= 2'
'            switches = switches + 1;'
'            changing = true;'
'            x0 = x; y0 = y;'
'            if switches == 1, goal = 0.4; else, goal = 0.0; end'
'            rearm = x + front_dist + 0.42;'
'        end'
'        if changing'
'            L_sw = 1.15;'
'            u = min(1.0, max(0.0, (x - x0) / L_sw));'
'            span = goal - y0;'
'            ref = y0 + span * u * u * (3.0 - 2.0 * u);'
'            slope = span * 6.0 * u * (1.0 - u) / L_sw;'
'            lat_corr = min(0.40, max(-0.40, 2.8 * (ref - y)));'
'            desired = atan2(slope, 1.0) + lat_corr;'
'            herr = atan2(sin(desired - theta), cos(desired - theta));'
'            turn = min(1.15, max(-1.15, 3.0 * herr));'
'            if u == 1.0 && abs(y - goal) < 0.08 && abs(theta) < 0.17 && isfinite(lane_error)'
'                changing = false; hits = 0;'
'            end'
'            target = 0.45;'
'        elseif x >= 10.0 && switches == 2'
'            target = 0.0; turn = 0.0; is_braking = true;'
'        elseif x >= 9.0 && switches == 2 && ~isfinite(lane_error)'
'            target = 0.75; turn = min(0.45, max(-0.45, -2.0 * theta));'
'        elseif ~isfinite(lane_error)'
'            target = 0.0; turn = 0.0;'
'        else'
'            target = 0.80;'
'            turn = min(0.65, max(-0.65, -0.014 * lane_error - 0.65 * theta));'
'        end'
'    end'
'    if target > 0.0 || is_braking'
'        if target > speed, rate = 0.5; else, rate = 1.0; end'
'        dv = min(rate * dt, max(-rate * dt, target - speed));'
'        speed = speed + dv;'
'    else'
'        speed = 0.0;'
'    end'
'    turn_limit = max(0.0, (0.89 - abs(speed)) / (0.203 / 2.0));'
'    if speed > 0.015'
'        w_cmd = min(turn_limit, max(-turn_limit, turn));'
'    else'
'        w_cmd = 0.0;'
'    end'
'    if is_braking && speed < 0.001, done = true; end'
'else'
'    speed = 0.0; w_cmd = 0.0;'
'end'
'v_cmd = speed;'
'if done, done_out = 1.0; else, done_out = 0.0; end'
'end'
}, newline);
end

function plot_simulink_summary(task, simOut)
    pose_ts = simOut.get('sim_pose');
    cmd_ts  = simOut.get('sim_cmd');
    t = pose_ts.Time;
    P = squeeze(pose_ts.Data);
    if size(P, 1) == 3 && size(P, 2) == numel(t), P = P.'; end
    C = squeeze(cmd_ts.Data);
    if size(C, 1) == 2 && size(C, 2) == numel(t), C = C.'; end

    figure('Name', sprintf('Simulink Task %d Output', task), 'Color', 'w', 'Position', [150, 140, 1000, 480]);
    subplot(2, 1, 1); hold on; grid on;
    plot(P(:, 1), P(:, 2), 'b-', 'LineWidth', 2.0);
    yline(-0.20, 'k-', 'LineWidth', 2); yline(0.20, 'k-', 'LineWidth', 2);
    if task == 2
        yline(0.60, 'k-', 'LineWidth', 2);
        rectangle('Position', [3.89, -0.09, 0.22, 0.18], 'FaceColor', [0.8 0.5 0.22]);
        rectangle('Position', [7.89, 0.31, 0.22, 0.18], 'FaceColor', [0.8 0.5 0.22]);
        ylim([-0.30, 0.70]);
    else
        ylim([-0.30, 0.30]);
    end
    xline(10.0, 'r--'); xlim([0, 10.6]);
    xlabel('X [m]'); ylabel('Y [m]');
    title(sprintf('Simulink Task %d Trajectory (Stop time = %.2f s)', task, t(end)));

    subplot(2, 1, 2); hold on; grid on;
    plot(cmd_ts.Time, C(:, 1), 'b-', 'LineWidth', 1.6, 'DisplayName', 'v_{cmd} [m/s]');
    plot(cmd_ts.Time, C(:, 2), 'r-', 'LineWidth', 1.6, 'DisplayName', '\omega_{cmd} [rad/s]');
    xlabel('Time [s]'); ylabel('Command');
    title('Simulink Control Commands (/cmd\_vel)');
    legend('Location', 'best');
end
