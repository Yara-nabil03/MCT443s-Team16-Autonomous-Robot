function img = render_lane_camera(x, y, theta, params, scanline_only)
%RENDER_LANE_CAMERA Renders a synthetic 180x240x3 uint8 RGB camera image
%matching Gazebo (task1_corrected.sdf / task2_steering_test.sdf).
%
%   img = render_lane_camera(x, y, theta, params)               % full 180x240 RGB
%   img = render_lane_camera(x, y, theta, params, true)         % fast scanline-only mode
%
%   When scanline_only is true, only row = floor(0.85*H) is ray-traced
%   (the exact row read by vision_observe_details.m), making headless runs
%   ~100x faster with bit-identical perception output.

    if nargin < 5
        scanline_only = false;
    end

    persistent cache
    W = params.camera.width;
    H = params.camera.height;
    fx = params.camera.fx;
    fy = params.camera.fy;
    cx = params.camera.cx;
    cy = params.camera.cy;
    row1 = floor(params.camera.scanline_frac * H) + 1;

    if isempty(cache) || cache.W ~= W || cache.H ~= H || abs(cache.fx - fx) > 1e-9
        [U, V] = meshgrid(0:(W - 1), 0:(H - 1));
        cache.W = W;
        cache.H = H;
        cache.fx = fx;
        cache.dy_b = -(U - cx) ./ fx;
        cache.dz_b = -(V - cy) ./ fy;
        cache.below_horizon = (V > cy);
    end

    ct = cos(theta);
    st = sin(theta);
    pc = params.camera.pose_body;
    x_c = x + ct * pc(1) - st * pc(2);
    y_c = y + st * pc(1) + ct * pc(2);
    z_c = params.init.z + pc(3);

    if scanline_only
        % Fast path: compute only the single scanline row (1 x W)
        dy_row = cache.dy_b(row1, :);
        dz_row = cache.dz_b(row1, :);
        s = -z_c ./ dz_row;
        valid_g = (s >= params.camera.near) & (s <= params.camera.far);

        Xw = x_c + ct * s - st * (s .* dy_row);
        Yw = y_c + st * s + ct * (s .* dy_row);

        fl = params.world.floor_rgb;
        Rrow = repmat(fl(1), 1, W);
        Grow = repmat(fl(2), 1, W);
        Brow = repmat(fl(3), 1, W);

        half_t = 0.5 * params.world.tape_width;
        in_track_x = valid_g & (Xw >= params.world.track_x(1)) & (Xw <= params.world.track_x(2));
        in_tape = false(1, W);
        for i = 1:numel(params.world.tape_y)
            in_tape = in_tape | (in_track_x & (abs(Yw - params.world.tape_y(i)) <= half_t));
        end
        tp = params.world.tape_rgb;
        Rrow(in_tape) = tp(1);
        Grow(in_tape) = tp(2);
        Brow(in_tape) = tp(3);

        % Check obstacle occlusion on the scanline row
        if ~isempty(params.world.obstacles) && any(in_tape)
            rx = ct - st * dy_row;
            ry = st + ct * dy_row;
            rz = dz_row;
            for k = 1:numel(params.world.obstacles)
                obs = params.world.obstacles(k);
                [tx1, tx2] = slab_interval(x_c, rx, obs.center(1) - 0.5*obs.size(1), obs.center(1) + 0.5*obs.size(1));
                [ty1, ty2] = slab_interval(y_c, ry, obs.center(2) - 0.5*obs.size(2), obs.center(2) + 0.5*obs.size(2));
                [tz1, tz2] = slab_interval(z_c, rz, obs.center(3) - 0.5*obs.size(3), obs.center(3) + 0.5*obs.size(3));
                t_enter = max(max(tx1, ty1), tz1);
                t_exit  = min(min(tx2, ty2), tz2);
                hit = (t_exit >= max(t_enter, params.camera.near)) & ...
                      (t_enter >= params.camera.near) & (t_enter < s);
                if any(hit)
                    Rrow(hit) = obs.rgb(1);
                    Grow(hit) = obs.rgb(2);
                    Brow(hit) = obs.rgb(3);
                end
            end
        end

        img = zeros(H, W, 3, 'uint8');
        img(row1, :, 1) = Rrow;
        img(row1, :, 2) = Grow;
        img(row1, :, 3) = Brow;
        if params.camera.noise_std > 0
            noisy = double(img(row1, :, :)) + params.camera.noise_std * randn(1, W, 3);
            img(row1, :, :) = uint8(min(255, max(0, round(noisy))));
        end
        return;
    end

    % Full 180x240 RGB render (used when LiveDashboard is enabled)
    dy_b = cache.dy_b;
    dz_b = cache.dz_b;
    below = cache.below_horizon;

    sky = params.world.sky_rgb;
    Rch = repmat(sky(1), H, W);
    Gch = repmat(sky(2), H, W);
    Bch = repmat(sky(3), H, W);
    zbuf = inf(H, W);

    s = inf(H, W);
    s(below) = -z_c ./ dz_b(below);
    valid_g = below & (s >= params.camera.near) & (s <= params.camera.far);

    Xw = x_c + ct * s - st * (s .* dy_b);
    Yw = y_c + st * s + ct * (s .* dy_b);

    in_floor = valid_g & ...
        (Xw >= params.world.floor_x(1)) & (Xw <= params.world.floor_x(2)) & ...
        (Yw >= params.world.floor_y(1)) & (Yw <= params.world.floor_y(2));

    fl = params.world.floor_rgb;
    Rch(in_floor) = fl(1);
    Gch(in_floor) = fl(2);
    Bch(in_floor) = fl(3);
    zbuf(in_floor) = s(in_floor);

    half_t = 0.5 * params.world.tape_width;
    in_track_x = valid_g & ...
        (Xw >= params.world.track_x(1)) & (Xw <= params.world.track_x(2));
    in_tape = false(H, W);
    for i = 1:numel(params.world.tape_y)
        yt = params.world.tape_y(i);
        in_tape = in_tape | (in_track_x & (abs(Yw - yt) <= half_t));
    end

    tp = params.world.tape_rgb;
    Rch(in_tape) = tp(1);
    Gch(in_tape) = tp(2);
    Bch(in_tape) = tp(3);

    for k = 1:numel(params.world.obstacles)
        obs = params.world.obstacles(k);
        ox_min = obs.center(1) - 0.5 * obs.size(1);
        ox_max = obs.center(1) + 0.5 * obs.size(1);
        oy_min = obs.center(2) - 0.5 * obs.size(2);
        oy_max = obs.center(2) + 0.5 * obs.size(2);
        oz_min = obs.center(3) - 0.5 * obs.size(3);
        oz_max = obs.center(3) + 0.5 * obs.size(3);

        dx_o = obs.center(1) - x_c;
        dy_o = obs.center(2) - y_c;
        x_cam_c = ct * dx_o + st * dy_o;
        if x_cam_c < -0.5 || x_cam_c > (params.camera.far + 0.5)
            continue;
        end

        [BX, BY, BZ] = ndgrid([ox_min, ox_max], [oy_min, oy_max], [oz_min, oz_max]);
        cx_w = BX(:) - x_c;
        cy_w = BY(:) - y_c;
        cz_w = BZ(:) - z_c;
        x_cam = ct * cx_w + st * cy_w;
        y_cam = -st * cx_w + ct * cy_w;
        z_cam = cz_w;

        if all(x_cam <= params.camera.near)
            continue;
        elseif any(x_cam <= params.camera.near)
            r1 = 1; r2 = H; c1 = 1; c2 = W;
        else
            u_proj = cx - fx * (y_cam ./ x_cam);
            v_proj = cy - fy * (z_cam ./ x_cam);
            c1 = max(1, floor(min(u_proj)) - 1);
            c2 = min(W, ceil(max(u_proj)) + 2);
            r1 = max(1, floor(min(v_proj)) - 1);
            r2 = min(H, ceil(max(v_proj)) + 2);
            if c1 > c2 || r1 > r2
                continue;
            end
        end

        dy_roi = dy_b(r1:r2, c1:c2);
        dz_roi = dz_b(r1:r2, c1:c2);
        rx = ct - st * dy_roi;
        ry = st + ct * dy_roi;
        rz = dz_roi;

        [tx1, tx2] = slab_interval(x_c, rx, ox_min, ox_max);
        [ty1, ty2] = slab_interval(y_c, ry, oy_min, oy_max);
        [tz1, tz2] = slab_interval(z_c, rz, oz_min, oz_max);

        t_enter = max(max(tx1, ty1), tz1);
        t_exit  = min(min(tx2, ty2), tz2);

        z_roi = zbuf(r1:r2, c1:c2);
        hit = (t_exit >= max(t_enter, params.camera.near)) & ...
              (t_enter >= params.camera.near) & ...
              (t_enter <= params.camera.far) & ...
              (t_enter < z_roi);

        if any(hit(:))
            z_roi(hit) = t_enter(hit);
            zbuf(r1:r2, c1:c2) = z_roi;

            base_c = double(obs.rgb);
            is_top = hit & (tz1 >= tx1) & (tz1 >= ty1);
            is_xface = hit & (tx1 >= ty1) & (tx1 > tz1);

            Rsub = Rch(r1:r2, c1:c2);
            Gsub = Gch(r1:r2, c1:c2);
            Bsub = Bch(r1:r2, c1:c2);

            Rsub(hit) = uint8(min(255, round(base_c(1) * 0.96)));
            Gsub(hit) = uint8(min(255, round(base_c(2) * 0.96)));
            Bsub(hit) = uint8(min(255, round(base_c(3) * 0.96)));
            Rsub(is_xface) = uint8(min(255, round(base_c(1) * 0.88)));
            Gsub(is_xface) = uint8(min(255, round(base_c(2) * 0.88)));
            Bsub(is_xface) = uint8(min(255, round(base_c(3) * 0.88)));
            Rsub(is_top) = uint8(min(255, round(base_c(1) * 1.06)));
            Gsub(is_top) = uint8(min(255, round(base_c(2) * 1.06)));
            Bsub(is_top) = uint8(min(255, round(base_c(3) * 1.06)));

            Rch(r1:r2, c1:c2) = Rsub;
            Gch(r1:r2, c1:c2) = Gsub;
            Bch(r1:r2, c1:c2) = Bsub;
        end
    end

    img = cat(3, Rch, Gch, Bch);

    if params.camera.noise_std > 0
        noisy = double(img) + params.camera.noise_std * randn(size(img));
        img = uint8(min(255, max(0, round(noisy))));
    end
end

function [t1, t2] = slab_interval(o, d, bmin, bmax)
    eps_d = 1e-12;
    parallel = abs(d) < eps_d;
    inv_d = zeros(size(d));
    inv_d(~parallel) = 1.0 ./ d(~parallel);

    ta = (bmin - o) .* inv_d;
    tb = (bmax - o) .* inv_d;
    t1 = min(ta, tb);
    t2 = max(ta, tb);

    if any(parallel(:))
        inside = (o >= bmin) && (o <= bmax);
        if inside
            t1(parallel) = -inf;
            t2(parallel) = inf;
        else
            t1(parallel) = inf;
            t2(parallel) = -inf;
        end
    end
end
