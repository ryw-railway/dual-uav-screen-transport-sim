function plannedReference = fc_plan_reference_timing(referenceCfg, scenario, nominalDurationS)
%FC_PLAN_REFERENCE_TIMING Build mass/inertia-aware timing for waypoint references.

if nargin < 3 || isempty(nominalDurationS)
    nominalDurationS = 10.0;
end

waypoints = referenceCfg.waypoints;
if iscell(waypoints)
    waypoints = cell2mat(waypoints);
end
waypoints = double(waypoints);

plannedReference = referenceCfg;
plannedReference.waypoints = waypoints;

segmentCount = max(size(waypoints, 1) - 1, 0);
if segmentCount < 1
    plannedReference.segment_start_s = 0;
    plannedReference.segment_end_s = max(nominalDurationS, eps);
    plannedReference.segment_duration_s = max(nominalDurationS, eps);
    plannedReference.total_duration_s = max(nominalDurationS, eps);
    plannedReference.effective_max_speed_mps = 0;
    plannedReference.effective_max_accel_mps2 = 0;
    plannedReference.effective_max_jerk_mps3 = 0;
    plannedReference.segment_speed_mps = 0;
    return;
end

baseSpeed = localReferenceField(referenceCfg, 'max_speed_mps', localNominalSpeed(waypoints, nominalDurationS));
baseAccel = localReferenceField(referenceCfg, 'max_accel_mps2', max(baseSpeed / max(nominalDurationS / segmentCount, eps), 0.25));
baseJerk = localReferenceField(referenceCfg, 'max_jerk_mps3', max(baseAccel, 0.25));

[massScale, thrustAccelLimit] = localMassInertiaScale(scenario);
if localMassScalingEnabled(referenceCfg)
    effectiveSpeed = baseSpeed * massScale;
    effectiveAccel = min(baseAccel, thrustAccelLimit) * massScale;
    effectiveJerk = baseJerk * max(0.35, massScale);
else
    effectiveSpeed = baseSpeed;
    effectiveAccel = min(baseAccel, thrustAccelLimit);
    effectiveJerk = baseJerk;
end

effectiveSpeed = max(effectiveSpeed, 0.05);
effectiveAccel = max(effectiveAccel, 0.05);
effectiveJerk = max(effectiveJerk, 0.05);

turnScale = localReferenceField(referenceCfg, 'turn_speed_scale', 0.65);
turnScale = max(0.15, min(1.0, turnScale));
segmentSpeed = effectiveSpeed .* ones(segmentCount, 1);
for idx = 2:size(waypoints, 1) - 1
    angle = localTurnAngle(waypoints(idx - 1, :), waypoints(idx, :), waypoints(idx + 1, :));
    if angle > 1e-6
        localScale = 1.0 - (1.0 - turnScale) * min(angle / pi, 1.0);
        segmentSpeed(idx - 1) = min(segmentSpeed(idx - 1), effectiveSpeed * localScale);
        segmentSpeed(idx) = min(segmentSpeed(idx), effectiveSpeed * localScale);
    end
end
segmentSpeed = max(segmentSpeed, 0.05);

segmentDuration = zeros(segmentCount, 1);
for idx = 1:segmentCount
    distance = norm(waypoints(idx + 1, :) - waypoints(idx, :));
    segmentDuration(idx) = localSegmentDuration(distance, segmentSpeed(idx), effectiveAccel, effectiveJerk);
end

totalDuration = sum(segmentDuration);
if totalDuration < eps
    totalDuration = max(nominalDurationS, eps);
    segmentDuration(:) = totalDuration / segmentCount;
end

plannedReference.segment_start_s = [0; cumsum(segmentDuration(1:end - 1))];
plannedReference.segment_end_s = cumsum(segmentDuration);
plannedReference.segment_duration_s = segmentDuration;
plannedReference.total_duration_s = totalDuration;
plannedReference.effective_max_speed_mps = effectiveSpeed;
plannedReference.effective_max_accel_mps2 = effectiveAccel;
plannedReference.effective_max_jerk_mps3 = effectiveJerk;
plannedReference.segment_speed_mps = segmentSpeed;
plannedReference.segment_accel_mps2 = effectiveAccel .* ones(segmentCount, 1);
end

function value = localReferenceField(referenceCfg, fieldName, defaultValue)
value = defaultValue;
if isfield(referenceCfg, fieldName) && ~isempty(referenceCfg.(fieldName))
    value = double(referenceCfg.(fieldName));
end
end

function tf = localMassScalingEnabled(referenceCfg)
tf = false;
if isfield(referenceCfg, 'payload_mass_speed_scale_enabled')
    tf = logical(referenceCfg.payload_mass_speed_scale_enabled);
end
if isfield(referenceCfg, 'planning_mode')
    mode = lower(char(string(referenceCfg.planning_mode)));
    tf = tf || strcmp(mode, 'mass_inertia_conservative');
end
end

function speed = localNominalSpeed(waypoints, nominalDurationS)
pathLength = sum(vecnorm(diff(waypoints, 1, 1), 2, 2));
speed = pathLength / max(nominalDurationS, eps);
speed = max(speed, 0.25);
end

function [scale, thrustAccelLimit] = localMassInertiaScale(scenario)
payloadMass = max(double(scenario.payload.mass_kg), 1.0);
vehicleCount = max(double(scenario.vehicle.count), 1.0);
vehicleMass = localScenarioField(scenario.vehicle, 'mass_kg', 1.0);
maxTotalThrust = localScenarioField(scenario.vehicle, 'max_total_thrust_n', vehicleMass * 9.81 * 2.0);
maxTilt = pi / 9;
if isfield(scenario.vehicle, 'dynamics') && isfield(scenario.vehicle.dynamics, 'max_tilt_rad')
    maxTilt = double(scenario.vehicle.dynamics.max_tilt_rad);
end

grossWeight = (payloadMass + vehicleCount * vehicleMass) * 9.81;
totalThrust = max(vehicleCount * maxTotalThrust, grossWeight + eps);
thrustMargin = max(0.08, min(0.65, (totalThrust - grossWeight) / totalThrust));
tiltAccelLimit = 9.81 * tan(maxTilt) * 0.55;
cableAccelLimit = inf;
if isfield(scenario, 'cables') && isfield(scenario.cables, 'max_tension_n')
    cableAccelLimit = vehicleCount * double(scenario.cables.max_tension_n) / payloadMass * 0.20;
end
thrustAccelLimit = min([tiltAccelLimit, cableAccelLimit, 9.81 * thrustMargin]);
thrustAccelLimit = max(thrustAccelLimit, 0.08);

massScale = sqrt(50.0 / max(payloadMass, 1.0));
massScale = max(0.35, min(1.15, massScale));
inertiaScale = 1.0;
if isfield(scenario.payload, 'inertia_kgm2')
    inertiaMean = mean(double(scenario.payload.inertia_kgm2));
    inertiaScale = sqrt(max(payloadMass, 1.0) * 0.18 / max(inertiaMean, eps));
    inertiaScale = max(0.55, min(1.05, inertiaScale));
end
marginScale = sqrt(thrustMargin / 0.35);
marginScale = max(0.45, min(1.0, marginScale));
scale = max(0.25, min(1.0, massScale * inertiaScale * marginScale));
end

function value = localScenarioField(inputStruct, fieldName, defaultValue)
value = defaultValue;
if isfield(inputStruct, fieldName) && ~isempty(inputStruct.(fieldName))
    value = double(inputStruct.(fieldName));
end
end

function angle = localTurnAngle(prevPoint, currentPoint, nextPoint)
incoming = currentPoint - prevPoint;
outgoing = nextPoint - currentPoint;
if norm(incoming) < eps || norm(outgoing) < eps
    angle = 0;
    return;
end
incoming = incoming ./ norm(incoming);
outgoing = outgoing ./ norm(outgoing);
angle = acos(max(-1, min(1, dot(incoming, outgoing))));
end

function duration = localSegmentDuration(distance, maxSpeed, maxAccel, maxJerk)
if distance <= eps
    duration = 0.0;
    return;
end
maxSpeed = max(maxSpeed, 0.05);
maxAccel = max(maxAccel, 0.05);
accelTime = maxSpeed / maxAccel;
accelDistance = maxSpeed * accelTime;
if distance > accelDistance
    duration = distance / maxSpeed + accelTime;
else
    duration = 2 * sqrt(distance / maxAccel);
end
jerkTime = sqrt(maxAccel / max(maxJerk, 0.05));
duration = duration + 0.5 * jerkTime;
end
