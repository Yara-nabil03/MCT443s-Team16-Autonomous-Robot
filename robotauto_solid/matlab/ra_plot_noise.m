function ra_plot_noise(T, c)
% RA_PLOT_NOISE  Figure for the noise-handling discussion.
%   T = R.log from ra_sim, or ra_simscape_log(out) from the Simscape model
figure('Color','w','Name',sprintf('Noise handling (noise %d, filter %d)', c.noise_on, c.filter_on));
tl = tiledlayout(3,1,'TileSpacing','compact');
title(tl, sprintf('Task %d   noise %s   noise handling %s', c.task, ...
      onoff(c.noise_on), onoff(c.filter_on)));
ok = T.t > c.f.cal_time;

nexttile; hold on; grid on; box on
plot(T.X, 100*T.Y, 'k', 'LineWidth', 1.5);
plot(T.X(ok), 100*T.Y_est(ok), 'r--', 'LineWidth', 1);
if c.filter_on && ismember('sig_Y', T.Properties.VariableNames)
    plot(T.X(ok), 100*(T.Y_est(ok) + 3*T.sig_Y(ok)), ':', 'Color', [1 0.5 0.5], 'LineWidth', 1);
    plot(T.X(ok), 100*(T.Y_est(ok) - 3*T.sig_Y(ok)), ':', 'Color', [1 0.5 0.5], 'LineWidth', 1, 'HandleVisibility', 'off');
    legend('true path', 'EKF estimate (encoders + gyro + camera)', 'EKF \pm 3\sigma bound', 'Location', 'best');
else
    legend('true path', 'estimated (encoders + gyro + camera)', 'Location', 'best');
end
ylabel('y [cm]'); xlabel('x [m]');
title('Position: truth vs EKF estimate');

nexttile; hold on; grid on; box on
plot(T.t, T.us_raw, '.', 'Color', [0.6 0.6 0.6], 'MarkerSize', 6);
plot(T.t, T.us, 'b', 'LineWidth', 1.2);
d = T.d; d(~isfinite(d)) = NaN;
plot(T.t, d, 'm', 'LineWidth', 1.2);
yline(c.g.switch_distance, 'r:', 'switch 1.10 m');
ylabel('range [m]'); xlabel('t [s]'); ylim([0 c.us_max + 0.1]);
legend('front ultrasonic raw', 'after median filter', 'obstacle distance in my lane', 'Location', 'best');
title('Ultrasonic: raw vs filtered');

nexttile; hold on; grid on; box on
plot(T.t, rad2deg(T.theta), 'k', 'LineWidth', 1.5);
plot(T.t(ok), rad2deg(T.th_est(ok)), 'r--');
if c.filter_on && ismember('sig_th', T.Properties.VariableNames)
    plot(T.t(ok), rad2deg(T.th_est(ok) + 3*T.sig_th(ok)), ':', 'Color', [1 0.5 0.5], 'LineWidth', 1);
    plot(T.t(ok), rad2deg(T.th_est(ok) - 3*T.sig_th(ok)), ':', 'Color', [1 0.5 0.5], 'LineWidth', 1, 'HandleVisibility', 'off');
    legend('true heading', 'EKF heading', 'EKF \pm 3\sigma bound', 'Location', 'best');
else
    legend('true heading', 'estimated heading', 'Location', 'best');
end
ylabel('\theta [deg]'); xlabel('t [s]');
title(sprintf('Heading (gyro bias estimated: %.4f rad/s)', T.bias_est(end)));
end

function s = onoff(x)
if x, s = 'ON'; else, s = 'OFF'; end
end
