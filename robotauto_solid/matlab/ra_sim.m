function R = ra_sim(task, noise_on, filter_on, show)
% RA_SIM  Quick run of the robotauto robot on the simple plant (no Simulink).
%   R = ra_sim(2)          % task 2, noise ON, filters ON
%   R = ra_sim(2, 1, 0)    % noise ON, filters OFF  (see what goes wrong)
%   R = ra_sim(1, 0)       % ideal sensors
% Plots: true vs estimated path, ultrasonic raw vs filtered, heading.
if nargin < 1, task = 2; end
[p, c] = ra_params;
c.task = task;
if nargin >= 2, c.noise_on = noise_on; end
if nargin >= 3, c.filter_on = filter_on; end
if nargin < 4, show = true; end
c.task2_visible = double(c.task == 2);
rng(c.noise_seed);

z  = [c.pose0; 0; 0; 0; 0; 0; 0];
ms = c.ls0;  ss = c.cs0;  es = c.es0;
nC = round(c.dt_ctrl/c.dt);  N = round(c.T_end/c.dt_ctrl);
L  = nan(N, 23);
names = {'cruise','lane change','recenter','finish','finished','blocked'};
mode_prev = -1;
for k = 1:N
    t = (k-1)*c.dt_ctrl;
    [cmd, ms, ss, es, y] = ra_controller(z(1:3), z(8:9), ms, ss, es, p, c);
    L(k,:) = [t, z(1:3)', y'];
    if show && y(11) ~= mode_prev && es(7) > 0.5
        fprintf('  t = %5.2f s  x = %5.2f m  y = %+.3f  -> %s\n', t, z(1), z(2), names{y(11)+1});
        mode_prev = y(11);
    end
    if y(11) >= 4 && abs(z(4)) < 1e-3, break, end
    for j = 1:nC
        k1 = ra_plant(z, cmd, p);
        k2 = ra_plant(z + c.dt/2*k1, cmd, p);
        k3 = ra_plant(z + c.dt/2*k2, cmd, p);
        k4 = ra_plant(z + c.dt*k3, cmd, p);
        z  = z + c.dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end
L = L(1:k,:);
T = array2table(L, 'VariableNames', {'t','X','Y','theta','d','us_L_raw','us_M_raw','us_R_raw', ...
    'us_L','us_M','us_R','X_est','Y_est','th_est','mode','lane_state','v','w','cam_dy','bias_est', ...
    'sig_X','sig_Y','sig_th'});
T(:, {'us_L_raw','us_R_raw','us_L','us_R'}) = [];      % one ultrasonic only
T = renamevars(T, {'us_M_raw','us_M'}, {'us_raw','us'});
i0 = find(T.v > 0, 1);  i1 = find(T.mode == 4, 1);
R.time = NaN;  if ~isempty(i0) && ~isempty(i1), R.time = T.t(i1) - T.t(i0); end
R.result = names{T.mode(end)+1};
R.final  = [T.X(end) T.Y(end)];
R.max_est_err_cm = 100*max(hypot(T.X - T.X_est, T.Y - T.Y_est));
R.max_heading_err_deg = rad2deg(max(abs(wrapToPi(T.theta - T.th_est))));
fprintf('Task %d, noise %d, filter %d: %s, time %.2f s, final x %.3f y %+.3f, max pose error %.1f cm, heading %.1f deg\n', ...
    task, c.noise_on, c.filter_on, R.result, R.time, R.final, R.max_est_err_cm, R.max_heading_err_deg);
if show
    R.lane = ra_check_lane(T.t, [T.X T.Y T.theta], p, c);
    ra_plot_noise(T, c);
end
R.log = T;
end
