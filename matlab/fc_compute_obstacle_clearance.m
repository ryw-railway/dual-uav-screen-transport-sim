function clearance = fc_compute_obstacle_clearance(points, obstacles)
%FC_COMPUTE_OBSTACLE_CLEARANCE Compute approximate clearance to scene obstacles.

if isempty(obstacles)
    clearance = NaN;
    return;
end

clearance = inf;
for obstacleIndex = 1:numel(obstacles)
    obstacle = obstacles(obstacleIndex);
    type = char(string(obstacle.type));
    switch type
        case 'slit_gate'
            center = localField(obstacle, 'center_m', [0 0 0]);
            normalAxis = char(string(localField(obstacle, 'normal_axis', 'x')));
            halfWidth = localField(obstacle, 'half_width_m', 1.0);
            halfHeight = localField(obstacle, 'half_height_m', 1.0);
            planeTolerance = localField(obstacle, 'plane_tolerance_m', 0.6);
            axisIndex = find('xyz' == normalAxis, 1);
            lateralAxes = setdiff(1:3, axisIndex);
            nearPlane = abs(points(:, axisIndex) - center(axisIndex)) <= planeTolerance;
            if any(nearPlane)
                localPoints = points(nearPlane, lateralAxes) - center(lateralAxes);
                margins = [halfWidth - abs(localPoints(:, 1)), halfHeight - abs(localPoints(:, 2))];
                clearance = min(clearance, min(margins, [], 'all'));
            else
                localPoints = points(:, lateralAxes) - center(lateralAxes);
                margins = [halfWidth - abs(localPoints(:, 1)), halfHeight - abs(localPoints(:, 2))];
                clearance = min(clearance, min(margins, [], 'all'));
            end
        case 'box'
            center = localField(obstacle, 'center_m', [0 0 0]);
            sizeValue = localField(obstacle, 'size_m', [1 1 1]);
            delta = abs(points - center) - sizeValue ./ 2;
            outside = max(delta, 0);
            signedDistance = vecnorm(outside, 2, 2) + min(max(delta, [], 2), 0);
            clearance = min(clearance, min(signedDistance));
    end
end

if isinf(clearance)
    clearance = NaN;
end
end

function value = localField(inputStruct, fieldName, defaultValue)
if isfield(inputStruct, fieldName)
    value = inputStruct.(fieldName);
else
    value = defaultValue;
end
if isnumeric(value)
    value = reshape(value, 1, []);
end
end
