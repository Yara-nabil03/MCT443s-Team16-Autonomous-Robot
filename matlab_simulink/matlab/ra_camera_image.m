function img = ra_camera_image(pose, c, rows, noise)
% RA_CAMERA_IMAGE  Simulated picture of the lane camera (greyscale 0..255).
%   pose  = TRUE [X; Y; theta] of the rear axle (only used to draw the scene)
%   rows  = image rows to draw (1..c.cam.H). Default: the full picture.
%   noise = 1 adds pixel noise and camera shake (default c.noise_on)
%   img   = numel(rows) x c.cam.W
%
% Pinhole camera: every pixel is a ray from the lens. The ray is followed to
% the floor, and the pixel takes the colour of what is there: grey floor,
% black tape, white start/finish line, or a box standing in the way.
k = c.cam;
if nargin < 3 || isempty(rows), rows = 1:k.H; end
if nargin < 4, noise = c.noise_on; end
rows = rows(:);

% camera shake: small random pitch and yaw errors in every frame
pitch = k.pitch;  yaw = pose(3);
if noise
    pitch = pitch + c.n.cam_shake*randn;
    yaw   = yaw   + c.n.cam_shake*randn;
end

% ray of every pixel, first in the robot directions (forward, left, up)
[u, v] = meshgrid(1:k.W, rows);
a  = -(u - (k.W + 1)/2)/k.f;                % to the left
b  = -(v - (k.H + 1)/2)/k.f;                % up
fw = cos(pitch) + b*sin(pitch);
up = b*cos(pitch) - sin(pitch);
dx = fw*cos(yaw) - a*sin(yaw);              % then in the world directions
dy = fw*sin(yaw) + a*cos(yaw);
cx = pose(1) + k.pos(1)*cos(pose(3)) - k.pos(2)*sin(pose(3));
cy = pose(2) + k.pos(1)*sin(pose(3)) + k.pos(2)*cos(pose(3));

% where the ray meets the floor
s = inf(size(up));  down = up < -1e-6;
s(down) = -k.pos(3)./up(down);
xg = cx + s.*dx;  yg = cy + s.*dy;

img = 200*ones(size(up));                   % background above the horizon
img(down) = 166;                            % grey floor
road = down & xg >= c.road_x(1) & xg <= c.road_x(2);
for x_line = [0 c.track_len]                % white start and finish lines
    img(road & abs(xg - x_line) <= 0.01 & yg >= -0.3 & yg <= 0.7) = 255;
end
tapes = [c.y_right - c.lane_w/2, c.y_right + c.lane_w/2];
if c.task == 2, tapes(3) = c.y_left + c.lane_w/2; end
for y_tape = tapes                          % black tapes
    img(road & abs(yg - y_tape) <= c.tape_w/2) = 5;
end

if c.task == 2                              % boxes hide what is behind them
    for i = 1:size(c.obs, 1)
        [t0x, t1x] = slab(cx, dx, c.obs(i,1), c.obs(i,1) + c.obs_size(1));
        [t0y, t1y] = slab(cy, dy, c.obs(i,2) - c.obs_size(2)/2, c.obs(i,2) + c.obs_size(2)/2);
        [t0z, t1z] = slab(k.pos(3), up, 0, c.obs_h);
        t0 = max(max(t0x, t0y), t0z);  t1 = min(min(t1x, t1y), t1z);
        hit = t1 >= t0 & t0 > 0 & t0 < s;
        img(hit) = 140;  s(hit) = t0(hit);
    end
end

if noise, img = img + c.n.cam_pixel*randn(size(img)); end
img = min(max(round(img), 0), 255);
end

function [t0, t1] = slab(p, d, lo, hi)
% distances at which the rays enter and leave the space between lo and hi
d(abs(d) < 1e-9) = 1e-9;
ta = (lo - p)./d;  tb = (hi - p)./d;
t0 = min(ta, tb);  t1 = max(ta, tb);
end
