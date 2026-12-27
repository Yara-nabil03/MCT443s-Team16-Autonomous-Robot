function geom = wheel_and_body_geometry(x, y, theta, params)
%WHEEL_AND_BODY_GEOMETRY Computes world-frame footprints of the robot
%chassis, left/right wheels, tape clearance, and obstacle clearance.
%
%   Used both for 2D visualization and for Section 7.2 performance scoring
%   (verifying zero obstacle collisions and checking outer-tape touches).

    ct = cos(theta);
    st = sin(theta);
    Rot = [ct, -st; st, ct];

    % 1. Chassis polygon (base_link.STL + front ultrasonic nose)
    xb1 = params.robot.body_x_min;
    xb2 = params.robot.body_x_max;
    yb1 = params.robot.body_y_min;
    yb2 = params.robot.body_y_max;
    body_local = [xb1, xb2, params.robot.front_tip_x, xb2, xb1; ...
                  yb1, yb1, 0.0,                      yb2, yb2];
    geom.body_world = Rot * body_local + [x; y];

    % 2. Wheel footprints (cylinder radius = 0.034, width = 0.027)
    r = params.robot.wheel_radius;
    hw = 0.5 * params.robot.wheel_width;
    xa = params.robot.x_axle;
    yL = params.robot.y_wheel_left;
    yR = params.robot.y_wheel_right;

    lw_local = [xa - r, xa + r, xa + r, xa - r; ...
                yL - hw, yL - hw, yL + hw, yL + hw];
    rw_local = [xa - r, xa + r, xa + r, xa - r; ...
                yR - hw, yR - hw, yR + hw, yR + hw];

    geom.left_wheel_world = Rot * lw_local + [x; y];
    geom.right_wheel_world = Rot * rw_local + [x; y];

    % 3. Outer tape clearance (Section 7.2: wheels must stay inside outer tape)
    %    Right outer tape spans [-0.209, -0.191], left outer tape spans
    %    [+0.191, +0.209] (Task 1) or [+0.591, +0.609] (Task 2).
    half_tape = 0.5 * params.world.tape_width;
    y_outer_min = min(params.world.outer_tape_y) + half_tape; % inner edge of right tape
    y_outer_max = max(params.world.outer_tape_y) - half_tape; % inner edge of outer-left tape

    all_wheel_x = [geom.left_wheel_world(1, :), geom.right_wheel_world(1, :)];
    all_wheel_y = [geom.left_wheel_world(2, :), geom.right_wheel_world(2, :)];

    % Only count tape contact while on the 0..10 m track
    on_track = any(all_wheel_x >= params.world.track_x(1) & ...
                   all_wheel_x <= params.world.track_x(2));
    if on_track
        clear_right = min(all_wheel_y) - y_outer_min; % > 0 means clear of right tape
        clear_left  = y_outer_max - max(all_wheel_y); % > 0 means clear of outer-left tape
        geom.outer_tape_clearance = min(clear_right, clear_left);
        geom.outer_tape_touch = (geom.outer_tape_clearance < 0);
    else
        geom.outer_tape_clearance = inf;
        geom.outer_tape_touch = false;
    end

    % 4. Obstacle collision & minimum clearance (SAT / AABB conservative check
    %    using full robot polygon: chassis + both wheels)
    robot_pts = [geom.body_world, geom.left_wheel_world, geom.right_wheel_world];
    min_obs_clear = inf;
    obs_collision = false;

    for k = 1:numel(params.world.obstacles)
        obs = params.world.obstacles(k);
        ox_min = obs.center(1) - 0.5 * obs.size(1);
        ox_max = obs.center(1) + 0.5 * obs.size(1);
        oy_min = obs.center(2) - 0.5 * obs.size(2);
        oy_max = obs.center(2) + 0.5 * obs.size(2);

        % Signed distance from each robot corner (plus edges sampled) to obstacle AABB
        dx = max([ox_min - robot_pts(1, :); zeros(1, size(robot_pts, 2)); robot_pts(1, :) - ox_max], [], 1);
        dy = max([oy_min - robot_pts(2, :); zeros(1, size(robot_pts, 2)); robot_pts(2, :) - oy_max], [], 1);
        dists = hypot(dx, dy);

        % Also check obstacle corners inside robot OBB
        obs_corners = [ox_min, ox_max, ox_max, ox_min; ...
                       oy_min, oy_min, oy_max, oy_max];
        obs_in_body = Rot' * (obs_corners - [x; y]);
        in_body = obs_in_body(1, :) >= xb1 & obs_in_body(1, :) <= params.robot.front_tip_x & ...
                  obs_in_body(2, :) >= (yR - hw) & obs_in_body(2, :) <= (yL + hw);

        if any(dists == 0) || any(in_body)
            obs_collision = true;
            min_obs_clear = 0.0;
        else
            min_obs_clear = min(min_obs_clear, min(dists));
        end
    end

    geom.obstacle_clearance = min_obs_clear;
    geom.obstacle_collision = obs_collision;
end
