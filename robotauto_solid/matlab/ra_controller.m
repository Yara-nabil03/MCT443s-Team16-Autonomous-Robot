function [cmd, ms, ss, es, y] = ra_controller(pose_true, qwheel, ms, ss, es, p, c)
% RA_CONTROLLER  One 20 ms step of the robotauto controller:
%   1. SENSOR MODELS  (with noise when c.noise_on = 1)
%        wheel encoders (quantised counts), gyro (noise + bias),
%        camera image (pixel noise, shake, missed frames) and black-tape
%        detection -> lane offset and heading (c.cam_model = 1),
%        1 front ultrasonic (noise, dropouts, false echoes)
%   2. NOISE HANDLING (when c.filter_on = 1)
%        encoder calibration, gyro bias calibration at standstill,
%        Lecture 9 Extended Kalman Filter (EKF):
%          - 50 Hz prediction with Jacobians Fp, F_drl & motion covariance Sigma_d
%          - ~16.7 Hz camera measurement update with Mahalanobis gate & Kalman gain K_t
%        median-of-3 filter on the ultrasonic (its last 3 readings)
%   3. MISSION CONTROLLER (ra_mission_step) on the ESTIMATED pose
%
%   pose_true = [X; Y; theta] from the simulator: used ONLY to generate the
%               sensor readings, never by the controller itself
%   qwheel    = [qL; qR] wheel angles [rad], forward positive (encoders)
%   ms, ss    = mission / speed memories (as the reference car model)
%   es        = estimator memory (37x1, initial c.es0):
%      1 X^  2 Y^  3 theta^  4 bias^  5 cal_sum  6 cal_n  7 cal_done
%      8 cntL_prev  9 cntR_prev  10 theta_true_prev  11 step
%      12:14 last 3 ultrasonic readings  21 filtered  24 raw
%      (15:20, 22:23, 25:26 are not used)
%      27 last camera offset  28 moving  29:37 P(:) 3x3 EKF covariance
%   cmd = [v; w],  y = 19x1 log, see the end of the file

n  = c.n;  f = c.f;  dt = c.dt_ctrl;
noise = c.noise_on > 0.5;  filt = c.filter_on > 0.5;
k  = es(11) + 1;  es(11) = k;
X = pose_true(1); Y = pose_true(2); th = pose_true(3);

% ================= 1a. wheel encoders =================
sc = [1 + noise*n.wheel_r_err; 1];               % left encoder reads 1 % too much
cnt = floor(sc.*qwheel(:)*c.enc_cpr/(2*pi));     % quantised counts
if k == 1, es(8:9) = cnt; end
dphi = (cnt - es(8:9))*2*pi/c.enc_cpr;           % wheel angle change
dphi(1) = dphi(1)/(1 + (noise && filt)*f.wheel_cal);  % calibrated left-wheel scale
es(8:9) = cnt;
ds   = p.r*dphi;                                 % arc length per wheel
v_enc = (ds(1) + ds(2))/2/dt;                    % forward kinematics
w_enc = (ds(2) - ds(1))/p.B/dt;

% ================= 1b. gyro =================
if k == 1, r_true = 0; else, r_true = wrap(th - es(10))/dt; end
es(10) = th;
r_meas = r_true + noise*(n.gyro_bias + n.gyro_sigma*randn);

% ================= 2a. gyro bias calibration (standing still) =================
if es(7) < 0.5
    es(5) = es(5) + r_meas;  es(6) = es(6) + 1;
    if es(6)*dt >= f.cal_time
        es(7) = 1;
        es(4) = filt*es(5)/es(6);                % bias = mean of the still readings
    end
    cmd = [0; 0];
    y = log_vec(es, ss, ms, cmd, 0, nan(3,1));
    return
end

% ================= 2b. EKF prediction update (Lecture 9 Slides 13-17) =================
P      = reshape(es(29:37), 3, 3);
ds_l   = ds(1);  ds_r = ds(2);
ds_avg = 0.5*(ds_r + ds_l);
th_old = es(3);
dth    = (r_meas - es(4))*dt;                    % heading increment from bias-corrected gyro
es(3)  = wrap(th_old + dth);
th_mid = wrap(th_old + 0.5*dth);
es(1)  = es(1) + ds_avg*cos(th_mid);             % midpoint odometry (Lecture 7 & 9)
es(2)  = es(2) + ds_avg*sin(th_mid);

b  = p.B;  cm = cos(th_mid);  sm = sin(th_mid);
Fp = [1, 0, -ds_avg*sm;
      0, 1,  ds_avg*cm;
      0, 0,  1];
F_drl = [0.5*cm - ds_avg/(2*b)*sm,  0.5*cm + ds_avg/(2*b)*sm;
         0.5*sm + ds_avg/(2*b)*cm,  0.5*sm - ds_avg/(2*b)*cm;
         1/b,                      -1/b];
Sigma_d = diag([f.kr*abs(ds_r), f.kl*abs(ds_l)]);
q_gyro  = (n.gyro_sigma*dt)^2 + (n.gyro_sigma/sqrt(max(es(6),1))*dt)^2;
P = Fp*P*Fp' + F_drl*Sigma_d*F_drl' + diag([0, 0, q_gyro]);
P = 0.5*(P + P');

% ================= 1c + 2c. camera: EKF measurement update (Slides 18-23) =================
mode = ms(6);
cam = nan(2,1);
if mod(k, 3) == 0 && (mode == 0 || mode == 3)    % camera used for lane keeping
    lanes = c.y_right;  if c.task == 2, lanes = [c.y_right c.y_left]; end
    seen = ~(noise && rand < n.cam_miss);
    if seen && c.cam_model > 0.5
        img = ra_camera_image(pose_true, c, c.cam.rows, noise);   % take the picture
        [seen, dy_m, th_m] = ra_lane_detect(img, c.cam.rows, c);  % find the tapes
    elseif seen
        [~, i] = min(abs(Y - lanes));
        dy_m = (Y - lanes(i)) + noise*n.cam_sigma_y*randn;   % offset from the lane centre
        th_m = th + noise*n.cam_sigma_th*randn;              % angle to the tapes
    end
    if seen
        cam  = [dy_m; th_m];
        [~, j] = min(abs(es(2) - lanes));         % lane the estimator thinks it is in
        y_cam = lanes(j) + dy_m;
        if filt
            H   = [0 1 0; 0 0 1];                             % observes [Y; theta]
            nu  = [y_cam - es(2); wrap(th_m - es(3))];        % innovation (Slide 20)
            S   = H*P*H' + f.R_cam;                           % innovation covariance Sigma_IN (Slide 21)
            d2  = nu'*(S\nu);                                 % Mahalanobis distance^2 (Slide 21)
            if d2 <= f.gate_g^2 && abs(dy_m) < f.cam_gate     % validation gate
                K = P*H'/S;                                   % optimal Kalman Gain (Slides 22-23)
                es(1:3) = es(1:3) + K*nu;
                es(3)   = wrap(es(3));
                P = (eye(3) - K*H)*P;                         % posterior covariance (Slides 22-23)
                P = 0.5*(P + P');
            end
        else
            es(2) = y_cam;                        % trust the raw camera completely
            es(3) = th_m;
        end
        es(27) = dy_m;
    end
end
es(29:37) = P(:);

% ================= 1d + 2d. front ultrasonic (10 Hz) =================
if mod(k, round(1/(c.us_rate*dt))) == 0
    rt = ra_ultrasonic(pose_true, c);                  % true range
    raw = rt;
    if noise
        u = rand;
        if u < n.us_dropout
            raw = c.us_max;                            % echo lost
        elseif u < n.us_dropout + n.us_spike
            raw = c.us_min + rand*min(rt, c.us_max);   % false short echo
        elseif rt < c.us_max
            raw = rt + (n.us_sigma0 + n.us_sigma_rel*rt)*randn;
        end
        raw = min(max(raw, c.us_min), c.us_max);
    end
    es(24) = raw;
    es(12:14) = [es(13:14); raw];                      % keep the last 3 pings
    if filt, us = median(es(12:14)); else, us = raw; end   % median-of-3 filter
    es(21) = us;

    % distance to an obstacle IN MY LANE, measured from the front face
    d = inf;
    if us < c.us_max
        xh = c.us_pos(1) + us*cos(c.us_pos(3));        % echo point, robot frame
        yh = c.us_pos(2) + us*sin(c.us_pos(3));
        if abs(yh) < c.corridor
            d = max(xh - c.tof_x, 0);
        end
    end
    ss(3) = d;
    g = c.g;                                           % detection debounce counters
    ms(7) = (g.emergency_stop_distance < d && d <= g.switch_distance)*(ms(7) + 1);
    ms(8) = (d > 1.5)*(ms(8) + 1);
end
ss(4) = 0;                                             % (mission's own ToF timer unused)

% ================= 3. mission controller on the ESTIMATE =================
pose_hat = es(1:3);
[cmd, ms, ss, ~, info] = ra_mission_step(pose_hat, ms, ss, p, c);
es(28) = es(28) + (cmd(1) > 0)*(es(28) == 0);
y = log_vec(es, ss, ms, cmd, info(2), cam);
end

% =====================================================================
function y = log_vec(es, ss, ms, cmd, lane_state, cam)
% 1 d_front  3 ultrasonic raw  6 ultrasonic filtered  8:10 X^ Y^ th^
% (2, 4, 5, 7 are not used)
% 11 mode  12 lane_state  13 v  14 w  15 camera offset  16 gyro bias estimate
% 17:19 EKF std devs [sigma_X; sigma_Y; sigma_theta]
P = reshape(es(29:37), 3, 3);
sig = sqrt(max(diag(P), 0));
y = [ss(3); NaN; es(24); NaN; NaN; es(21); NaN; es(1:3); ms(6); lane_state; cmd; cam(1); es(4); sig];
end

function a = wrap(a)
a = atan2(sin(a), cos(a));
end
