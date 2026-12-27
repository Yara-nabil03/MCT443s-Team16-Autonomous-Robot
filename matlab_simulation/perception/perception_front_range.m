function dist = perception_front_range(scan, params)
%PERCEPTION_FRONT_RANGE Line-for-line MATLAB port of control/perception.py
%(Perception.scan) publishing /road/front from /front_center/scan.
%
%   Filters scan rays with |angle| <= 0.07 rad, then returns:
%     - min(valid) if any ray is within [range_min, range_max]
%     - +Inf if any filtered ray is +Inf
%     - NaN otherwise

    half_angle = params.front.perception_half_angle; % 0.07 rad
    angles = scan.angle_min + (0:(numel(scan.ranges) - 1)) * scan.angle_increment;
    mask = abs(angles) <= half_angle;
    values = scan.ranges(mask);

    valid = values(values >= scan.range_min & values <= scan.range_max);
    if ~isempty(valid)
        dist = min(valid);
    elseif any(isinf(values) & values > 0)
        dist = inf;
    else
        dist = nan;
    end
end
