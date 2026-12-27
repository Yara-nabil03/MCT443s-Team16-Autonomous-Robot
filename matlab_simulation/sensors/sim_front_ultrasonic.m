function scan = sim_front_ultrasonic(x, y, theta, params)
%SIM_FRONT_ULTRASONIC Simulates the Gazebo front_center_range narrow GPU
%ray ultrasonic proxy from worlds/task2_steering_test.sdf.
%
%   Sensor specs (SDF):
%     pose relative to base_link: [0.1399, 0.0022119, -0.016293], yaw=0
%     samples = 9, min_angle = -0.13 rad, max_angle = +0.13 rad
%     range_min = 0.05 m, range_max = 3.0 m, update_rate = 10 Hz
%
%   Returns a LaserScan-equivalent struct with ranges, angles, sensor
%   world origin, and ray endpoints for 2D visualization.

    ct = cos(theta);
    st = sin(theta);
    ps = params.front.pose_body;

    xs = x + ct * ps(1) - st * ps(2);
    ys = y + st * ps(1) + ct * ps(2);
    zs = params.init.z + ps(3);

    n = params.front.samples;
    angles = params.front.angles;
    ranges = inf(1, n);
    rmin = params.front.range_min;
    rmax = params.front.range_max;

    for i = 1:n
        phi = theta + angles(i);
        dx = cos(phi);
        dy = sin(phi);
        best = inf;

        for k = 1:numel(params.world.obstacles)
            obs = params.world.obstacles(k);
            oz_min = obs.center(3) - 0.5 * obs.size(3);
            oz_max = obs.center(3) + 0.5 * obs.size(3);
            if zs < oz_min || zs > oz_max
                continue;
            end
            ox_min = obs.center(1) - 0.5 * obs.size(1);
            ox_max = obs.center(1) + 0.5 * obs.size(1);
            oy_min = obs.center(2) - 0.5 * obs.size(2);
            oy_max = obs.center(2) + 0.5 * obs.size(2);

            d_hit = ray_aabb_2d(xs, ys, dx, dy, ox_min, ox_max, oy_min, oy_max);
            if d_hit < best
                best = d_hit;
            end
        end

        if isfinite(best)
            if params.front.noise_std > 0
                best = best + params.front.noise_std * randn();
            end
            if best >= rmin && best <= rmax
                ranges(i) = best;
            elseif best < rmin
                ranges(i) = -inf;
            else
                ranges(i) = inf;
            end
        else
            ranges(i) = inf;
        end
    end

    % Compute world ray endpoints for plotting
    plot_r = ranges;
    plot_r(~isfinite(plot_r)) = rmax;
    end_x = xs + plot_r .* cos(theta + angles);
    end_y = ys + plot_r .* sin(theta + angles);

    scan = struct();
    scan.origin = [xs, ys];
    scan.angle_min = params.front.min_angle;
    scan.angle_max = params.front.max_angle;
    scan.angle_increment = params.front.angle_increment;
    scan.angles = angles;
    scan.range_min = rmin;
    scan.range_max = rmax;
    scan.ranges = ranges;
    scan.end_x = end_x;
    scan.end_y = end_y;
end

function d = ray_aabb_2d(ox, oy, dx, dy, xmin, xmax, ymin, ymax)
    d = inf;
    eps_d = 1e-12;

    if abs(dx) < eps_d
        if ox < xmin || ox > xmax
            return;
        end
        tx1 = -inf; tx2 = inf;
    else
        t1 = (xmin - ox) / dx;
        t2 = (xmax - ox) / dx;
        tx1 = min(t1, t2); tx2 = max(t1, t2);
    end

    if abs(dy) < eps_d
        if oy < ymin || oy > ymax
            return;
        end
        ty1 = -inf; ty2 = inf;
    else
        t1 = (ymin - oy) / dy;
        t2 = (ymax - oy) / dy;
        ty1 = min(t1, t2); ty2 = max(t1, t2);
    end

    t_enter = max(tx1, ty1);
    t_exit = min(tx2, ty2);
    if t_exit >= max(t_enter, 0.0)
        if t_enter >= 0.0
            d = t_enter;
        else
            d = 0.0;
        end
    end
end
