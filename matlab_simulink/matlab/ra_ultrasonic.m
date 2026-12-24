function r = ra_ultrasonic(pose, c)
% RA_ULTRASONIC  TRUE (noise-free) range of the front ultrasonic sensor.
%   pose = true [X; Y; theta] of the rear axle,  r = range [m]
% The sensor's cone (c.us_fov) is modelled by c.us_rays rays; every ray is
% intersected with every box (slab method); the sensor returns the nearest
% echo, or c.us_max when nothing is in range.
r  = c.us_max;
if c.task ~= 2 || c.sensor_on < 0.5, return, end
th = pose(3);
Rm = [cos(th) -sin(th); sin(th) cos(th)];
angles = linspace(-c.us_fov/2, c.us_fov/2, c.us_rays);
s = pose(1:2) + Rm*c.us_pos(1:2)';                % sensor position (world)
for a = angles
    psi = th + c.us_pos(3) + a;
    dx = cos(psi);  dy = sin(psi);
    for k = 1:size(c.obs,1)
        bx = [c.obs(k,1), c.obs(k,1) + c.obs_size(1)];
        by = c.obs(k,2) + [-1 1]*c.obs_size(2)/2;
        t = ray_box(s, dx, dy, bx, by);
        if t < r, r = t; end
    end
end
end

function t = ray_box(s, dx, dy, bx, by)
% distance along the ray s + t*[dx dy] to an axis-aligned box (inf if missed)
t0 = -inf;  t1 = inf;
if abs(dx) < 1e-12
    if s(1) < bx(1) || s(1) > bx(2), t = inf; return, end
else
    ta = (bx - s(1))/dx;  t0 = max(t0, min(ta));  t1 = min(t1, max(ta));
end
if abs(dy) < 1e-12
    if s(2) < by(1) || s(2) > by(2), t = inf; return, end
else
    ta = (by - s(2))/dy;  t0 = max(t0, min(ta));  t1 = min(t1, max(ta));
end
if t1 >= t0 && t0 > 0, t = t0; else, t = inf; end
end
