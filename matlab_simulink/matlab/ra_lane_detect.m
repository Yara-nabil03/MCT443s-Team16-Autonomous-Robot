function [ok, dy, th, dbg] = ra_lane_detect(img, rows, c)
% RA_LANE_DETECT  Finds the two black tapes of my lane in the camera image.
% Uses ONLY the image and the camera mounting (never the true pose).
%   img, rows = picture rows from the camera and their row numbers
%   ok  = 1 when the lane was found
%   dy  = robot offset from the lane centre [m]  (left positive)
%   th  = robot heading relative to the lane [rad]
%
%   1. Threshold : pixels darker than k.dark are "tape"
%   2. Runs      : group neighbouring dark pixels, keep tape-sized groups
%   3. Project   : pixel column -> metres on the floor (inverse perspective)
%   4. Pair      : one tape on each side of the camera, one lane width apart
%   5. Line fit  : lane centre  y = a + m*x  through all rows
%                  -> heading th = -atan(m), offset dy = -a*cos(th)
k = c.cam;  rows = rows(:);  n = numel(rows);
xc = nan(n,1);  yc = nan(n,1);  uL = nan(n,1);  uR = nan(n,1);
for i = 1:n
    % distance on the floor seen by this row
    b  = -(rows(i) - (k.H + 1)/2)/k.f;
    up = b*cos(k.pitch) - sin(k.pitch);
    if up >= -1e-6, continue, end
    s  = -k.pos(3)/up;
    x  = s*(cos(k.pitch) + b*sin(k.pitch));

    dark = img(i,:) < k.dark;                              % 1. threshold
    e  = diff([0 dark 0]);                                 % 2. runs
    u1 = find(e == 1);  u2 = find(e == -1) - 1;
    w  = (u2 - u1 + 1)*s/k.f;                              %    width [m]
    keep = u1 > 1 & u2 < k.W & w > 0.4*c.tape_w & w < 2.5*c.tape_w;
    um = (u1(keep) + u2(keep))/2;
    y  = -(um - (k.W + 1)/2)*s/k.f;                        % 3. project
    il = find(y > 0, 1, 'last');                           % 4. nearest tape on
    ir = find(y < 0, 1, 'first');                          %    each side
    if isempty(il) || isempty(ir), continue, end
    if abs((y(il) - y(ir)) - c.lane_w) > k.width_tol, continue, end
    xc(i) = k.pos(1) + x;                                  % robot frame
    yc(i) = k.pos(2) + (y(il) + y(ir))/2;
    uL(i) = um(il);  uR(i) = um(ir);
end
g  = isfinite(xc);
ok = nnz(g) >= k.min_rows;
dy = NaN;  th = NaN;
if ok                                                      % 5. line fit
    am = [ones(nnz(g),1), xc(g)] \ yc(g);
    th = -atan(am(2));
    dy = -am(1)*cos(th);
    % the points must really lie on one line, at a believable angle
    r = yc(g) - [ones(nnz(g),1), xc(g)]*am;
    if max(abs(r)) > k.fit_tol || abs(th) > k.max_angle
        ok = false;  dy = NaN;  th = NaN;
    end
end
dbg.uL = uL;  dbg.uR = uR;  dbg.rows = rows;
end
