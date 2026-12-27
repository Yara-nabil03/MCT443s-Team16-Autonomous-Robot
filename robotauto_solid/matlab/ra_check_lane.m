function R = ra_check_lane(t, Z, p, c)
% CHECK_LANE  Verification plot + tape-touch / collision count.
%   t : N x 1 time,  Z : N x >=3 [X Y theta ...]   (e.g. out.z_log)
% Counts how many times a WHEEL touches an OUTER tape (spec 7.2: 3 touches
% = 1 mark penalty) and whether the body ever overlaps an obstacle.
% The middle tape in Task 2 has to be crossed to change lanes, so it is
% drawn but not counted.
if nargin < 3, [p, c] = ra_params; end
X = Z(:,1); Y = Z(:,2); TH = Z(:,3); N = numel(t);

% outer tape inner edges
half = c.lane_w/2 - c.tape_w/2;
if c.task == 1
    y_lo = c.y_right - half;  y_hi = c.y_right + half;  mids = [];
else
    y_lo = c.y_right - half;  y_hi = c.y_left + half;   mids = (c.y_right + c.y_left)/2;
end

% wheel footprint corners in the body frame (4 wheels x 4 corners)
wc = [0  p.B/2;  0 -p.B/2;  p.a 0;  p.a 0];   % L wheel, R wheel, caster (x2)
cr = [ p.r  p.wheel_w/2;  p.r -p.wheel_w/2; -p.r  p.wheel_w/2; -p.r -p.wheel_w/2];
pts = zeros(16,2); k = 0;
for i = 1:4, for j = 1:4, k = k+1; pts(k,:) = wc(i,:) + cr(j,:); end, end
body = [-p.x_rear -p.W_body/2; p.x_front -p.W_body/2; ...
         p.x_front  p.W_body/2; -p.x_rear  p.W_body/2];

touch = false(N,1); hit = false(N,1); ymin = zeros(N,1); ymax = zeros(N,1);
for n = 1:N
    Rm = [cos(TH(n)) -sin(TH(n)); sin(TH(n)) cos(TH(n))];
    w  = (Rm*pts')' + [X(n) Y(n)];
    ymin(n) = min(w(:,2)); ymax(n) = max(w(:,2));
    touch(n) = ymin(n) <= y_lo || ymax(n) >= y_hi;
    if c.task == 2
        b = (Rm*body')' + [X(n) Y(n)];
        for o = 1:size(c.obs,1)
            ox = [c.obs(o,1), c.obs(o,1) + c.obs_size(1)];
            oy = c.obs(o,2) + [-1 1]*c.obs_size(2)/2;
            % conservative bounding-box overlap test
            if max(b(:,1)) > ox(1) && min(b(:,1)) < ox(2) && ...
               max(b(:,2)) > oy(1) && min(b(:,2)) < oy(2)
                hit(n) = true;
            end
        end
    end
end
R.touch_events = sum(diff([0; touch]) == 1);
R.collision    = any(hit);
R.margin_lo    = min(ymin) - y_lo;      % >0 means clear [m]
R.margin_hi    = y_hi - max(ymax);
i10 = find(X >= c.track_len, 1);
if isempty(i10), R.t_finish = NaN; else, R.t_finish = t(i10); end

figure('Color','w','Name','Lane check'); hold on; axis equal; grid on
xl = [-0.5 c.track_len + 0.5];
h1 = plot(xl, (y_lo - c.tape_w/2)*[1 1], 'k', 'LineWidth', 4);
plot(xl, (y_hi + c.tape_w/2)*[1 1], 'k', 'LineWidth', 4);
for m = mids, plot(xl, [m m], 'k--', 'LineWidth', 2); end
if c.task == 2
    for o = 1:size(c.obs,1)
        rectangle('Position', [c.obs(o,1), c.obs(o,2) - c.obs_size(2)/2, c.obs_size], ...
                  'FaceColor', [0.85 0.6 0.3]);
    end
end
h2 = plot(X, Y, 'b', 'LineWidth', 1.5);
h3 = plot(X, ymin, 'r:');  plot(X, ymax, 'r:');
xlabel('x [m]'); ylabel('y [m]');
title(sprintf('Task %d: %d tape touches, collision = %d, x=10 m at %.2f s', ...
      c.task, R.touch_events, R.collision, R.t_finish));
legend([h1 h2 h3], {'outer tape', 'robot centre path', 'wheel outer edges'}, ...
       'Location', 'best');
disp(R)
end
