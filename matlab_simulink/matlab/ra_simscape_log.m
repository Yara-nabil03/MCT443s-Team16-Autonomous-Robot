function T = ra_simscape_log(out)
% RA_SIMSCAPE_LOG  Simscape run -> the same table as ra_sim (R.log), so the
% same plots work:   out = sim('robotauto_sim2');  T = ra_simscape_log(out);
%                    ra_plot_noise(T, c)
t = out.t_log(:);
P = to_rows(out.pose_log);
Y = to_rows(out.ra_log);
n = min([numel(t), size(P,1), size(Y,1)]);
L = [t(1:n), P(1:n,:), Y(1:n,:)];
T = array2table(L, 'VariableNames', {'t','X','Y','theta','d','us_L_raw','us_M_raw','us_R_raw', ...
    'us_L','us_M','us_R','X_est','Y_est','th_est','mode','lane_state','v','w','cam_dy','bias_est', ...
    'sig_X','sig_Y','sig_th'});
T(:, {'us_L_raw','us_R_raw','us_L','us_R'}) = [];      % one ultrasonic only
T = renamevars(T, {'us_M_raw','us_M'}, {'us_raw','us'});
end

function M = to_rows(A)
if ndims(A) == 3
    M = squeeze(A).';
else
    M = A;
end
end
