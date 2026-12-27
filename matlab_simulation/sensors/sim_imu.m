function imu_msg = sim_imu(theta_true, w_true, t, params)
%SIM_IMU Simulates the 30 Hz chassis_imu sensor (/imu/data).
%
%   Outputs quaternion [w, x, y, z] and yaw extracted using the exact
%   formula from task1_race_sprint.py and task2_race.py:
%     yaw = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy^2 + qz^2))

    yaw_meas = theta_true + params.imu.yaw_bias;
    if params.imu.yaw_noise_std > 0
        yaw_meas = yaw_meas + params.imu.yaw_noise_std * randn();
    end
    yaw_meas = atan2(sin(yaw_meas), cos(yaw_meas));

    qw = cos(0.5 * yaw_meas);
    qx = 0.0;
    qy = 0.0;
    qz = sin(0.5 * yaw_meas);

    imu_msg = struct();
    imu_msg.stamp = t;
    imu_msg.orientation = struct('w', qw, 'x', qx, 'y', qy, 'z', qz);
    imu_msg.yaw = atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
    imu_msg.angular_velocity_z = w_true;
end
