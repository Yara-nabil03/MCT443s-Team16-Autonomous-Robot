function [plant, odom_state] = diff_drive_step(plant, odom_state, v_cmd, w_cmd, dt, params)
%DIFF_DRIVE_STEP Advances differential-drive rigid-body kinematics and
%wheel-encoder odometry by one physics step dt.
%
%   Mathematical Model (Differential Drive with Rear-Axle Offset):
%     Commanded wheel angular velocities (DiffDrive plugin):
%       w_L = (v - (L/2) * w) / R
%       w_R = (v + (L/2) * w) / R
%     where L = 0.203 m (wheel_separation), R = 0.034 m (wheel_radius).
%
%     No-slip constraint applies at the rear axle midpoint A, located at
%     x_axle = -0.059031 m in base_link (so d_axle = -x_axle = +0.059031 m
%     behind base_link):
%       x_A_dot = v_true * cos(theta)
%       y_A_dot = v_true * sin(theta)
%       theta_dot = w_true
%     Base_link pose:
%       x_b = x_A + d_axle * cos(theta)
%       y_b = y_A + d_axle * sin(theta)
%
%     Wheel Encoder Odometry (DiffDrive /odom):
%       Integrates wheel displacements (dphi_L, dphi_R) using midpoint
%       integration in the odom frame. Optional yaw/lateral slip models
%       the wheel-slip odometry drift observed during Gazebo lane changes.

    L = params.robot.wheel_separation;
    R = params.robot.wheel_radius;
    d_axle = -params.robot.x_axle; % +0.059031 m (base_link ahead of rear axle)
    tau = params.robot.motor_tau;

    % Target wheel angular velocities from /cmd_vel
    wL_cmd = (v_cmd - 0.5 * L * w_cmd) / R;
    wR_cmd = (v_cmd + 0.5 * L * w_cmd) / R;

    % Optional first-order motor/wheel actuator lag
    if tau > 0
        alpha = min(1.0, dt / tau);
        plant.wL = plant.wL + alpha * (wL_cmd - plant.wL);
        plant.wR = plant.wR + alpha * (wR_cmd - plant.wR);
    else
        plant.wL = wL_cmd;
        plant.wR = wR_cmd;
    end

    % Encoder-measured body velocities (from actual wheel angular speeds)
    v_enc = 0.5 * R * (plant.wL + plant.wR);
    w_enc = (R / L) * (plant.wR - plant.wL);

    % True ground velocities (optionally perturbed by yaw/lateral wheel slip)
    v_true = v_enc;
    w_true = w_enc * (1.0 - params.robot.wheel_slip_yaw);
    v_lat_slip = params.robot.wheel_slip_lat * w_enc; % lateral caster/tire slip

    % Midpoint (RK2) integration of true robot pose
    theta_mid = plant.theta + 0.5 * w_true * dt;
    if params.robot.use_axle_offset
        % Track rear axle center A, then recover base_link rigidly
        x_A = plant.x - d_axle * cos(plant.theta);
        y_A = plant.y - d_axle * sin(plant.theta);
        x_A = x_A + (v_true * cos(theta_mid) - v_lat_slip * sin(theta_mid)) * dt;
        y_A = y_A + (v_true * sin(theta_mid) + v_lat_slip * cos(theta_mid)) * dt;
        plant.theta = wrap_angle(plant.theta + w_true * dt);
        plant.x = x_A + d_axle * cos(plant.theta);
        plant.y = y_A + d_axle * sin(plant.theta);
    else
        plant.x = plant.x + (v_true * cos(theta_mid) - v_lat_slip * sin(theta_mid)) * dt;
        plant.y = plant.y + (v_true * sin(theta_mid) + v_lat_slip * cos(theta_mid)) * dt;
        plant.theta = wrap_angle(plant.theta + w_true * dt);
    end

    plant.v = v_true;
    plant.w = w_true;
    plant.phiL = plant.phiL + plant.wL * dt;
    plant.phiR = plant.phiR + plant.wR * dt;

    % Wheel Encoder Odometry Integration (exact Gazebo DiffDrive /odom model)
    dphiL = plant.wL * dt;
    dphiR = plant.wR * dt;
    ds = 0.5 * R * (dphiL + dphiR);
    dth = (R / L) * (dphiR - dphiL);
    th_mid_o = odom_state.theta + 0.5 * dth;
    odom_state.x = odom_state.x + ds * cos(th_mid_o);
    odom_state.y = odom_state.y + ds * sin(th_mid_o);
    odom_state.theta = wrap_angle(odom_state.theta + dth);
    odom_state.v = v_enc;
    odom_state.w = w_enc;
end

function a = wrap_angle(a)
    a = atan2(sin(a), cos(a));
end
