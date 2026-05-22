function ref = fc_generate_reference(referenceCfg, currentTime, totalTime)
%FC_GENERATE_REFERENCE Generate reference position and velocity.

waypoints = referenceCfg.waypoints;
if iscell(waypoints)
    waypoints = cell2mat(waypoints);
end
waypoints = double(waypoints);

if size(waypoints, 1) == 1
    ref.position = reshape(waypoints(1, :), 1, []);
    ref.velocity = [0, 0, 0];
    ref.acceleration = [0, 0, 0];
    ref.jerk_limited_speed_mps = 0;
    ref.segment_index = 1;
    ref.is_complete = true;
    ref.is_hold = true;
    ref.yaw = 0;
    return;
end

segmentCount = size(waypoints, 1) - 1;
isHold = false;
if isfield(referenceCfg, 'segment_start_s') && isfield(referenceCfg, 'segment_end_s')
    segmentStart = reshape(double(referenceCfg.segment_start_s), [], 1);
    segmentEnd = reshape(double(referenceCfg.segment_end_s), [], 1);
    if isfield(referenceCfg, 'segment_hold_end_s')
        segmentHoldEnd = reshape(double(referenceCfg.segment_hold_end_s), [], 1);
    else
        segmentHoldEnd = segmentEnd;
    end
    if isfield(referenceCfg, 'total_duration_s')
        totalTime = double(referenceCfg.total_duration_s);
    end
    if currentTime >= totalTime
        segmentIndex = segmentCount;
        localRatio = 1.0;
    else
        segmentIndex = find(currentTime <= segmentHoldEnd + 1e-12, 1, 'first');
        if isempty(segmentIndex)
            segmentIndex = segmentCount;
        end
        segmentIndex = max(1, min(segmentCount, segmentIndex));
        segmentDuration = max(segmentEnd(segmentIndex) - segmentStart(segmentIndex), eps);
        if currentTime > segmentEnd(segmentIndex) + 1e-12
            localRatio = 1.0;
            isHold = true;
        else
            localRatio = (currentTime - segmentStart(segmentIndex)) / segmentDuration;
            localRatio = max(0.0, min(1.0, localRatio));
        end
    end
else
    normalized = min(max(currentTime / max(totalTime, eps), 0), 1.0);
    phase = normalized * segmentCount;
    if normalized >= 1.0
        segmentIndex = segmentCount;
        localRatio = 1.0;
    else
        segmentIndex = min(segmentCount - 1, floor(phase)) + 1;
        localRatio = phase - floor(phase);
    end
end

p0 = waypoints(segmentIndex, :);
p1 = waypoints(segmentIndex + 1, :);

segmentDuration = localSegmentDuration(referenceCfg, totalTime, segmentCount, segmentIndex);
profile = '';
if isfield(referenceCfg, 'profile')
    profile = lower(char(string(referenceCfg.profile)));
end

pathType = localSegmentPathType(referenceCfg, segmentIndex);
if startsWith(pathType, "arc_")
    [ref.position, ref.velocity, ref.acceleration] = localArcSegmentReference( ...
        referenceCfg, p0, p1, segmentIndex, localRatio, segmentDuration, profile, pathType);
elseif contains(profile, 's_curve')
    smoothRatio = 10 * localRatio^3 - 15 * localRatio^4 + 6 * localRatio^5;
    smoothRate = 30 * localRatio^2 - 60 * localRatio^3 + 30 * localRatio^4;
    smoothAccel = 60 * localRatio - 180 * localRatio^2 + 120 * localRatio^3;
    ref.position = reshape(p0 + (p1 - p0) * smoothRatio, 1, []);
    ref.velocity = reshape((p1 - p0) * (smoothRate / segmentDuration), 1, []);
    ref.acceleration = reshape((p1 - p0) * (smoothAccel / max(segmentDuration^2, eps)), 1, []);
else
    ref.position = reshape(p0 + (p1 - p0) * localRatio, 1, []);
    ref.velocity = reshape((p1 - p0) / segmentDuration, 1, []);
    ref.acceleration = [0, 0, 0];
end
[ref.velocity, ref.acceleration, ref.jerk_limited_speed_mps] = localLimitReferenceKinematics( ...
    ref.velocity, ref.acceleration, ref.position, p0, p1, localRatio, referenceCfg);
if isHold
    ref.position = reshape(p1, 1, []);
    ref.velocity = [0, 0, 0];
    ref.acceleration = [0, 0, 0];
    ref.jerk_limited_speed_mps = 0;
end
ref.segment_index = segmentIndex;
ref.is_complete = currentTime >= totalTime - 1e-12;
ref.is_hold = isHold;
if ref.is_complete
    ref.position = reshape(waypoints(end, :), 1, []);
    ref.velocity = [0, 0, 0];
    ref.acceleration = [0, 0, 0];
    ref.is_hold = true;
end
ref.yaw = 0;

if isfield(referenceCfg, 'yaw_waypoints_rad') && ~isempty(referenceCfg.yaw_waypoints_rad)
    ref.yaw = localYawWaypointReference(referenceCfg, segmentIndex, localRatio);
elseif isfield(referenceCfg, 'heading_mode') && strcmp(referenceCfg.heading_mode, 'path_tangent')
    ref.yaw = localPathTangentYaw(referenceCfg, waypoints, segmentIndex, localRatio, ref, p0, p1);
elseif isfield(referenceCfg, 'heading_mode') && strcmp(referenceCfg.heading_mode, 'spin')
    yawRate = 0.25;
    if isfield(referenceCfg, 'yaw_rate_rads')
        yawRate = referenceCfg.yaw_rate_rads;
    end
    ref.yaw = yawRate * currentTime;
end
end

function yaw = localYawWaypointReference(referenceCfg, segmentIndex, localRatio)
yawWaypoints = reshape(double(referenceCfg.yaw_waypoints_rad), [], 1);
fromIndex = min(segmentIndex, numel(yawWaypoints));
toIndex = min(segmentIndex + 1, numel(yawWaypoints));
fromYaw = yawWaypoints(fromIndex);
toYaw = yawWaypoints(toIndex);
if numel(yawWaypoints) == 1
    yaw = yawWaypoints(1);
    return;
end
yaw = localBlendAngle(fromYaw, toYaw, localSmoothstep(localRatio));
end

function yaw = localPathTangentYaw(referenceCfg, waypoints, segmentIndex, localRatio, ref, p0, p1)
segmentCount = size(waypoints, 1) - 1;
yaw = localNearestSegmentYaw(waypoints, segmentIndex);
if isnan(yaw)
    yawVector = ref.velocity(1:2);
    if norm(yawVector) <= eps
        if ref.is_complete && size(waypoints, 1) >= 2
            yawVector = waypoints(end, 1:2) - waypoints(end - 1, 1:2);
        else
            yawVector = p1(1:2) - p0(1:2);
        end
    end
    if norm(yawVector) > eps
        yaw = atan2(yawVector(2), yawVector(1));
    else
        yaw = 0.0;
    end
end

blendFraction = localYawBlendFraction(referenceCfg);
if blendFraction <= 0
    return;
end

if segmentIndex < segmentCount && localRatio > 1 - blendFraction
    nextYaw = localNearestSegmentYaw(waypoints, segmentIndex + 1);
    if ~isnan(nextYaw)
        blend = (localRatio - (1 - blendFraction)) / blendFraction;
        yaw = localBlendAngle(yaw, nextYaw, localSmoothstep(blend));
    end
elseif segmentIndex > 1 && localRatio < blendFraction
    previousYaw = localNearestSegmentYaw(waypoints, segmentIndex - 1);
    if ~isnan(previousYaw)
        blend = localRatio / blendFraction;
        yaw = localBlendAngle(previousYaw, yaw, localSmoothstep(blend));
    end
end
end

function blendFraction = localYawBlendFraction(referenceCfg)
blendFraction = 0.0;
if isfield(referenceCfg, 'yaw_blend_fraction')
    blendFraction = double(referenceCfg.yaw_blend_fraction);
elseif isfield(referenceCfg, 'corner_blend_fraction')
    blendFraction = 0.5 * double(referenceCfg.corner_blend_fraction);
end
blendFraction = max(0.0, min(0.45, blendFraction));
end

function yaw = localNearestSegmentYaw(waypoints, segmentIndex)
yaw = localSegmentYaw(waypoints, segmentIndex);
if ~isnan(yaw)
    return;
end
segmentCount = size(waypoints, 1) - 1;
for index = segmentIndex + 1:segmentCount
    yaw = localSegmentYaw(waypoints, index);
    if ~isnan(yaw)
        return;
    end
end
for index = segmentIndex - 1:-1:1
    yaw = localSegmentYaw(waypoints, index);
    if ~isnan(yaw)
        return;
    end
end
end

function yaw = localSegmentYaw(waypoints, segmentIndex)
delta = waypoints(segmentIndex + 1, 1:2) - waypoints(segmentIndex, 1:2);
if norm(delta) <= eps
    yaw = NaN;
else
    yaw = atan2(delta(2), delta(1));
end
end

function value = localBlendAngle(fromAngle, toAngle, amount)
amount = max(0.0, min(1.0, amount));
value = fromAngle + localWrapAngle(toAngle - fromAngle) * amount;
end

function value = localSmoothstep(value)
value = max(0.0, min(1.0, value));
value = 3 * value^2 - 2 * value^3;
end

function wrapped = localWrapAngle(value)
wrapped = mod(value + pi, 2 * pi) - pi;
end

function segmentDuration = localSegmentDuration(referenceCfg, totalTime, segmentCount, segmentIndex)
if isfield(referenceCfg, 'segment_duration_s')
    durations = reshape(double(referenceCfg.segment_duration_s), [], 1);
    segmentDuration = max(durations(segmentIndex), eps);
else
    segmentDuration = max(totalTime / segmentCount, eps);
end
end

function pathType = localSegmentPathType(referenceCfg, segmentIndex)
pathType = "linear";
if ~isfield(referenceCfg, 'segment_path_types') || isempty(referenceCfg.segment_path_types)
    return;
end
types = string(referenceCfg.segment_path_types);
if numel(types) < segmentIndex || strlength(types(segmentIndex)) == 0
    return;
end
pathType = lower(types(segmentIndex));
end

function [position, velocity, acceleration] = localArcSegmentReference(referenceCfg, p0, p1, segmentIndex, localRatio, segmentDuration, profile, pathType)
center = localSegmentArcCenter(referenceCfg, segmentIndex);
fromAngle = atan2(p0(2) - center(2), p0(1) - center(1));
angleDelta = localArcAngleDelta(p0, p1, center, pathType);
radius = norm(p0(1:2) - center(1:2));
if radius <= eps || abs(angleDelta) <= eps
    position = reshape(p0, 1, []);
    velocity = [0 0 0];
    acceleration = [0 0 0];
    return;
end

[pathRatio, ratioRate, ratioAccel] = localSegmentRatioKinematics(localRatio, segmentDuration, profile);
angle = fromAngle + angleDelta * pathRatio;
angleRate = angleDelta * ratioRate;
angleAccel = angleDelta * ratioAccel;
radial = [cos(angle), sin(angle), 0];
tangent = [-sin(angle), cos(angle), 0];
z0 = p0(3);
z1 = p1(3);
zDelta = z1 - z0;

position = center + radius .* radial;
position(3) = z0 + zDelta * pathRatio;
velocity = radius * angleRate .* tangent + [0 0 zDelta * ratioRate];
acceleration = radius * angleAccel .* tangent - radius * angleRate^2 .* radial + [0 0 zDelta * ratioAccel];
position = reshape(position, 1, []);
velocity = reshape(velocity, 1, []);
acceleration = reshape(acceleration, 1, []);
end

function [pathRatio, ratioRate, ratioAccel] = localSegmentRatioKinematics(localRatio, segmentDuration, profile)
if contains(profile, 's_curve')
    pathRatio = 10 * localRatio^3 - 15 * localRatio^4 + 6 * localRatio^5;
    ratioRate = (30 * localRatio^2 - 60 * localRatio^3 + 30 * localRatio^4) / segmentDuration;
    ratioAccel = (60 * localRatio - 180 * localRatio^2 + 120 * localRatio^3) / max(segmentDuration^2, eps);
else
    pathRatio = localRatio;
    ratioRate = 1 / segmentDuration;
    ratioAccel = 0;
end
end

function center = localSegmentArcCenter(referenceCfg, segmentIndex)
center = [0 0 0];
if ~isfield(referenceCfg, 'segment_arc_centers_m') || isempty(referenceCfg.segment_arc_centers_m)
    return;
end
centers = referenceCfg.segment_arc_centers_m;
if iscell(centers)
    centers = cell2mat(centers);
end
centers = double(centers);
if size(centers, 1) >= segmentIndex && size(centers, 2) >= 3
    center = reshape(centers(segmentIndex, 1:3), 1, []);
end
end

function angleDelta = localArcAngleDelta(p0, p1, center, pathType)
fromAngle = atan2(p0(2) - center(2), p0(1) - center(1));
toAngle = atan2(p1(2) - center(2), p1(1) - center(1));
if strcmp(pathType, "arc_cw")
    angleDelta = -mod(fromAngle - toAngle, 2 * pi);
else
    angleDelta = mod(toAngle - fromAngle, 2 * pi);
end
if abs(angleDelta) < 1e-12
    angleDelta = 0.0;
end
end

function [velocity, acceleration, limitSpeed] = localLimitReferenceKinematics(velocity, acceleration, position, p0, p1, localRatio, referenceCfg)
speedScale = 1.0;
if isfield(referenceCfg, 'corner_blend_fraction') && referenceCfg.corner_blend_fraction > 0
    blendFraction = max(min(referenceCfg.corner_blend_fraction, 0.49), eps);
    edgeRatio = min(localRatio, 1 - localRatio);
    if edgeRatio < blendFraction
        normalized = max(0, min(1, edgeRatio / blendFraction));
        speedScale = speedScale * (3 * normalized^2 - 2 * normalized^3);
    end
end

maxSpeed = inf;
if isfield(referenceCfg, 'max_speed_mps') && referenceCfg.max_speed_mps > 0
    maxSpeed = referenceCfg.max_speed_mps;
end
if isfield(referenceCfg, 'effective_max_speed_mps') && referenceCfg.effective_max_speed_mps > 0
    maxSpeed = min(maxSpeed, referenceCfg.effective_max_speed_mps);
end
if isfield(referenceCfg, 'max_accel_mps2') && referenceCfg.max_accel_mps2 > 0
    distanceToEndpoint = min(norm(position - p0), norm(p1 - position));
    accelSpeed = sqrt(2 * referenceCfg.max_accel_mps2 * max(distanceToEndpoint, 0));
    maxSpeed = min(maxSpeed, max(accelSpeed, 0));
end
if isfield(referenceCfg, 'effective_max_accel_mps2') && referenceCfg.effective_max_accel_mps2 > 0
    distanceToEndpoint = min(norm(position - p0), norm(p1 - position));
    accelSpeed = sqrt(2 * referenceCfg.effective_max_accel_mps2 * max(distanceToEndpoint, 0));
    maxSpeed = min(maxSpeed, max(accelSpeed, 0));
end

speed = norm(velocity);
limitSpeed = maxSpeed;
if speed <= eps
    return;
end
targetSpeed = min(speed * speedScale, maxSpeed);
scale = targetSpeed / max(speed, eps);
velocity = velocity ./ speed .* targetSpeed;
acceleration = acceleration .* scale;
end
