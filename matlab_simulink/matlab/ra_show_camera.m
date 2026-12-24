function ra_show_camera(task, X, dy, th_deg)
% RA_SHOW_CAMERA  Picture of what the robot sees and what it detects.
%   ra_show_camera                  % task 2, 2.6 m, on the right lane centre
%   ra_show_camera(1, 3, 0.05, 4)   % task 1, x = 3 m, 5 cm left, turned 4 deg
% green = tapes found, red = lane centre, title = detected against true values
if nargin < 1, task = 2; end
if nargin < 2, X = 2.6; end
if nargin < 3, dy = 0; end
if nargin < 4, th_deg = 0; end
[~, c] = ra_params;  c.task = task;
img = ra_camera_image([X; c.y_right + dy; deg2rad(th_deg)], c);
r   = c.cam.rows(:);
[ok, dy_m, th_m, d] = ra_lane_detect(img(r,:), r, c);
figure('Color', 'w', 'Name', 'Lane camera');
image(repmat(uint8(img), 1, 1, 3));  axis image;  hold on
for i = 1:numel(r), plot([1 c.cam.W], r(i)*[1 1], ':', 'Color', [0.3 0.6 1]); end
plot(d.uL, r, 'go', d.uR, r, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 5);
plot((d.uL + d.uR)/2, r, 'r.-', 'MarkerSize', 14, 'LineWidth', 1.5);
xlabel('column [px]');  ylabel('row [px]');
if ok
    title(sprintf('offset %+.1f cm (true %+.1f)    heading %+.1f deg (true %+.1f)', ...
          100*dy_m, 100*dy, rad2deg(th_m), th_deg));
else
    title('lane not found');
end
end
