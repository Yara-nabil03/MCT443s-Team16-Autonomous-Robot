function [cmd, ms_new, ss_new, d, info] = ra_mission_step(pose, ms, ss, p, c)
% RA_MISSION_STEP  Mission controller for the robotauto robot.
% Same logic as the reference car's mission_step.m (Gazebo controller port). For this
% robot the pose is the ESTIMATED pose (encoders + gyro + camera fusion) and
% the range comes from the filtered front ultrasonic (ra_controller.m), which
% writes it into ss(3) and the detect/clear counters ms(7:8) (c.tof_external = 1).
%
% Original description:
% A port of Simulation/ros_integration/mission_controller.py (+ adaptive_speed.py,
% motor_limits.py, lane_follower_imu.py) with driving_settings_real_car.yaml
% (values in c.g, set in amr_params.m), so Simscape, the simple plant and
% Gazebo all drive with the same modes, speeds, trigger distance and limits.
%
%   pose = [X; Y; theta]  rear-axle pose in the track frame
%          (x along the course, right-lane centre y = 0, y to the left)
%   ms   = mission memory  (12x1, initial value c.ls0)
%   ss   = speed/sensor memory (5x1, initial value c.cs0)
%   cmd  = [v; w]  -> /cmd_vel linear.x, angular.z
%   d    = held ToF range [m] (inf = nothing in range), for scopes
%   info = [mode; lane_state; v_cap; wheel_rpm_peak]
%
% Modes (ms(6)): 0 cruise, 1 lane change, 2 recenter, 3 finish, 4 finished,
%                5 blocked
%
% Differences from Gazebo, by necessity: the pose comes from the simulator
% instead of encoder+gyro odometry corrected by the camera, and the camera
% lane error is computed from that pose with the same camera geometry.

g  = c.g;
X  = pose(1); Y = pose(2); th = pose(3);
dt = c.dt_ctrl;
ms_new = ms;  ss_new = ss;

% ---------- yaw rate (the gyro) from successive headings ----------
if ss(5) > 0.5
    r = wrapang(th - ss(2))/dt;
else
    r = 0;
end
ss_new(2) = th;
ss_new(5) = 1;

% ---------- ToF: new sample at c.tof_rate, held in between ----------
ss_new(4) = ss(4) + dt;
newSample = c.tof_external < 0.5 && (ss(5) < 0.5 || ss_new(4) >= 1/c.tof_rate - 1e-9);
if newSample
    ss_new(4) = 0;
    dr = c.us_max;   % (ra_controller always supplies the range)
    if dr >= c.us_max, dr = inf; end           % nothing seen -> inf, like Range msg
    ss_new(3) = dr;
    % detection counters (mission_controller.receive_range)
    if g.emergency_stop_distance < dr && dr <= g.switch_distance
        ms_new(7) = ms(7) + 1;
    else
        ms_new(7) = 0;
    end
    if dr > 1.5, ms_new(8) = ms(8) + 1; else, ms_new(8) = 0; end
end
rng = ss_new(3);
d   = rng;

mode    = ms_new(6);
lane_y  = ms_new(1);
remain  = g.goal_x - X;
v_cap   = 0;  w = 0;
stopNow = false;

% ---------- terminal and safety states ----------
if mode >= 4
    stopNow = true;
elseif rng <= g.emergency_stop_distance
    mode = 5;  stopNow = true;
elseif X >= g.goal_x - 0.005
    if c.task == 1 || ms_new(11) >= 2, mode = 4; else, mode = 5; end
    stopNow = true;
end

% ---------- CRUISE: lane following + obstacle trigger ----------
if ~stopNow && mode == 0
    if X >= g.goal_x - g.finish_control_distance
        mode = 3;
    elseif c.task == 2 && ms_new(11) < 2
        if ms_new(9) < 0.5 && ms_new(8) >= 3 && X >= ms_new(10)
            ms_new(9) = 1;                                   % re-arm
        end
        if ms_new(9) > 0.5 && ms_new(7) >= 2
            if rng < g.close_obstacle_distance
                mode = 5;  stopNow = true;                   % too close to swerve
            else                                             % begin_switch
                ms_new(2)  = c.y_left + c.y_right - lane_y;  % the other lane
                ms_new(3)  = X;
                ms_new(4)  = Y;
                ms_new(5)  = min(max(rng - 0.25, 0.45), 0.90);
                ms_new(10) = X + c.tof_x + rng + 0.25;
                ms_new(9)  = 0;
                mode = 1;
            end
        end
    end
end

% ---------- LANE CHANGE: smooth-step path, gyro-damped steering ----------
if ~stopNow && mode == 1
    x0 = ms_new(3);  L = ms_new(5);  y_next = ms_new(2);
    if X >= x0 + L - 0.04 && abs(Y - y_next) < 0.025 && abs(th) < 0.06
        [ms_new, mode] = complete_switch(ms_new);
    elseif X >= x0 + L + 0.10 && abs(Y - y_next) <= 0.06 && abs(th) <= 0.35 ...
            && rng > 0.45
        ms_new(1)  = y_next;  ms_new(12) = X;  mode = 2;     % begin_recenter
    elseif X > x0 + L + 0.45
        mode = 5;  stopNow = true;                           % travel limit
    else
        La = g.lane_change_lookahead;
        s  = min(max((X + La - x0)/L, 0), 1);
        path_y = ms_new(4) + (y_next - ms_new(4))*s^3*(10 - 15*s + 6*s^2);
        path_err = wrapang(atan2(path_y - Y, La) - th);
        w = min(max(g.lane_change_steering_gain*path_err - 0.10*r, ...
                    -g.lane_change_yaw_limit), g.lane_change_yaw_limit);
        v_cap = target_speed(g, 1, 0, path_err, w, rng, remain);
    end
end

% ---------- RECENTER: slow roll onto the new lane centre ----------
if ~stopNow && mode == 2
    lane_y = ms_new(1);
    if X - ms_new(12) > 0.55 || abs(Y - lane_y) > 0.09 || abs(th) > 0.45
        mode = 5;  stopNow = true;
    elseif abs(Y - lane_y) < 0.025 && abs(th) < 0.06 && abs(cam_error(Y - lane_y, th)) < 0.20
        [ms_new, mode] = complete_switch(ms_new);            % -> cruise below
    else
        path_err = wrapang(atan2(lane_y - Y, 0.24) - th);
        w = min(max(2.5*path_err - 0.12*r, -0.55), 0.55);
        v_cap = min([g.cruise_speed, g.recenter_speed, g.correction_speed, g.lane_change_speed]);
        if abs(th) > 0.22 || abs(Y - lane_y) > 0.06, v_cap = min(v_cap, 0.08); end
        if rng <= g.close_obstacle_distance, v_cap = min(v_cap, g.close_obstacle_speed); end
    end
end

% ---------- FINISH: hold the lane, brake to the goal ----------
if ~stopNow && mode == 3
    lane_y = ms_new(1);
    w = min(max(-1.8*th + 2.6*(lane_y - Y) - 0.10*r, -0.25), 0.25);
    v_cap = target_speed(g, 2, 0, th, w, rng, remain);
end

% ---------- CRUISE steering (also right after a completed lane change) ----------
if ~stopNow && mode == 0
    lane_y = ms_new(1);
    e_n = cam_error(Y - lane_y, th);     % camera error from pose + camera geometry
    w_cam = 0;
    if abs(e_n) > 0.015, w_cam = min(max(-0.8*e_n, -0.5), 0.5); end
    h_fb = 0;
    if abs(th) > deg2rad(0.5), h_fb = -0.45*th; end
    w = min(max(w_cam + h_fb - 0.10*r, -0.5), 0.5);
    v_cap = target_speed(g, 0, e_n, th, w, rng, remain);
end

% ---------- speed reference ramp + motor RPM limit (apply_reference) ----------
if stopNow
    v = 0;  w = 0;
else
    v_cap = min(v_cap, linear_limit(w, g.motor_rpm_limit, p));
    dec = g.deceleration;
    if mode == 3 || remain <= g.finish_slow_distance
        dec = min(dec, g.finish_deceleration);
    end
    if v_cap <= 0
        v = 0;                                   % safety stop bypasses the ramp
    else
        v = min(max(v_cap, max(0, ss(1) - dec*dt)), ss(1) + g.acceleration*dt);
    end
end
ss_new(1) = v;
[v, w] = clamp_twist(v, w, g.motor_rpm_limit, p);  % constrain_command
ms_new(6) = mode;

cmd = [v; w];
rpm = max(abs([v - 0.5*p.B*w, v + 0.5*p.B*w]))*60/(2*pi*p.r);
info = [mode; lane_state(ms_new, c); v_cap; rpm];
end

% =====================================================================
function e_n = cam_error(dy, th)
% Normalised camera lateral error, inverted from the ground projection in
% mission_controller.correct_lateral_position (camera 25.22 deg pitch,
% 53.5 deg HFOV, look-ahead 0.5634 m ahead of the rear axle).
pitch = deg2rad(25.22);
k_lat = tan(deg2rad(53.5/2))*0.135384/sin(pitch);       % 0.160 m per unit error
fwd   = 0.135384/tan(pitch) + 0.275961;                 % 0.563 m
e_n   = (dy + tan(th)*fwd)/k_lat;
end

function [ms, mode] = complete_switch(ms)
ms(1)  = ms(2);            % new lane centre
ms(11) = ms(11) + 1;       % switches
ms(7)  = 0;  ms(8) = 0;    % detect / clear counters
mode   = 0;
end

function s = lane_state(ms, c)
% 0 keep right, 1 change to left, 2 keep left, 3 change to right
if ms(6) == 1
    if ms(2) > ms(1), s = 1; else, s = 3; end
else
    if abs(ms(1) - c.y_left) < 1e-6, s = 2; else, s = 0; end
end
end

function v = target_speed(g, mode, lane_err, head_err, w_cmd, rng, remain)
% adaptive_speed.target_speed  (mode 0 cruise, 1 lane change, 2 finish)
cruise = g.cruise_speed;
if isnan(rng) || rng <= g.emergency_stop_distance || remain <= 0.005
    v = 0;  return
end
switch mode
    case 0
        if abs(lane_err) >= 0.35 || abs(head_err) >= 0.35, v = 0; return, end
        sev = max([(abs(lane_err) - g.lane_error_slow)/(g.lane_error_full_slow - g.lane_error_slow), ...
                   (abs(head_err) - g.heading_slow)/(g.heading_full_slow - g.heading_slow), ...
                   (abs(w_cmd) - g.turn_rate_slow)/(g.turn_rate_full_slow - g.turn_rate_slow)]);
        v = cruise - (cruise - min(cruise, g.correction_speed))*min(max(sev, 0), 1);
    case 1
        v = min(cruise, g.lane_change_speed)*min(max(1 - max(0, abs(head_err) - 0.25)/0.65, 0), 1);
    otherwise
        cap = cruise;
        if remain <= g.finish_slow_distance, cap = min(cruise, g.finish_speed); end
        v = cap*min(max(1 - abs(head_err)/0.35, 0), 1);
end
approach = min(cruise, g.obstacle_approach_speed);
if isfinite(rng)
    if rng < g.close_obstacle_distance
        obs_cap = g.close_obstacle_speed;
    else
        low  = g.switch_distance - 0.05;
        frac = min(max((rng - low)/(g.obstacle_slow_distance - low), 0), 1);
        obs_cap = approach + (cruise - approach)*frac;
    end
    brake_cap = sqrt(approach^2 + 2*g.deceleration*max(0, rng - g.switch_distance));
    v = min([v, obs_cap, brake_cap]);
end
fdec = min(g.deceleration, g.finish_deceleration);
v = min(v, sqrt(2*fdec*remain));
if remain <= g.finish_slow_distance
    v = min(v, g.finish_speed);
else
    v = min(v, sqrt(g.finish_speed^2 + 2*fdec*(remain - g.finish_slow_distance)));
end
v = max(0, v);
end

function vmax = linear_limit(w, rpm, p)
% motor_limits.linear_limit: forward speed left at a given yaw rate
vmax = max(0, 2*pi*p.r*rpm/60 - 0.5*p.B*abs(w));
end

function [v, w] = clamp_twist(v, w, rpm, p)
% motor_limits.clamp_twist: scale (v, w) so neither wheel exceeds rpm
peak = max(abs([v - 0.5*p.B*w, v + 0.5*p.B*w]))*60/(2*pi*p.r);
if peak > 0
    sc = min(1, rpm/peak);
    v = v*sc;  w = w*sc;
end
end

function a = wrapang(a)
a = atan2(sin(a), cos(a));
end
