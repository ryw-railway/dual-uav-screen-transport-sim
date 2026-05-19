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
    ref.yaw = 0;
    return;
end

segmentCount = size(waypoints, 1) - 1;
if isfield(referenceCfg, 'segment_start_s') && isfield(referenceCfg, 'segment_end_s')
    segmentStart = reshape(double(referenceCfg.segment_start_s), [], 1);
    segmentEnd = reshape(double(referenceCfg.segment_end_s), [], 1);
    if isfield(referenceCfg, 'total_duration_s')
        totalTime = double(referenceCfg.total_duration_s);
    end
    if currentTime >= totalTime
        segmentIndex = segmentCount;
        localRatio = 1.0;
    else
        segmentIndex = find(currentTime <= segmentEnd + 1e-12, 1, 'first');
        segmentIndex = max(1, min(segmentCount, segmentIndex));
        segmentDuration = max(segmentEnd(segmentIndex) - segmentStart(segmentIndex), eps);
        localRatio = (currentTime - segmentStart(segmentIndex)) / segmentDuration;
        localRatio = max(0.0, min(1.0, localRatio));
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

if contains(profile, 's_curve')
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
ref.segment_index = segmentIndex;
ref.is_complete = currentTime >= totalTime - 1e-12;
if ref.is_complete
    ref.position = reshape(waypoints(end, :), 1, []);
    ref.velocity = [0, 0, 0];
    ref.acceleration = [0, 0, 0];
end
ref.yaw = 0;

if isfield(referenceCfg, 'heading_mode') && strcmp(referenceCfg.heading_mode, 'path_tangent')
    ref.yaw = atan2(ref.velocity(2), ref.velocity(1));
elseif isfield(referenceCfg, 'heading_mode') && strcmp(referenceCfg.heading_mode, 'spin')
    yawRate = 0.25;
    if isfield(referenceCfg, 'yaw_rate_rads')
        yawRate = referenceCfg.yaw_rate_rads;
    end
    ref.yaw = yawRate * currentTime;
end
end

function segmentDuration = localSegmentDuration(referenceCfg, totalTime, segmentCount, segmentIndex)
if isfield(referenceCfg, 'segment_duration_s')
    durations = reshape(double(referenceCfg.segment_duration_s), [], 1);
    segmentDuration = max(durations(segmentIndex), eps);
else
    segmentDuration = max(totalTime / segmentCount, eps);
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
