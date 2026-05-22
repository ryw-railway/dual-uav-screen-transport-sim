function metrics = fc_evaluate_metrics(result, scenario)
%FC_EVALUATE_METRICS Compute paper-level metrics.

positionError = vecnorm(result.payloadPosition - result.referencePosition, 2, 2);
swingDeg = abs(localWrapAngle(result.swingAngleRad)) * 180 / pi;
flatTensions = result.tensions(:);
meanTension = mean(flatTensions);
variance = mean((flatTensions - meanTension) .^ 2);

metrics = struct();
metrics.max_payload_tracking_error_m = max(positionError);
metrics.rms_payload_tracking_error_m = sqrt(mean(positionError .^ 2));
metrics.final_payload_tracking_error_m = positionError(end);
metrics.max_swing_deg = max(swingDeg);
metrics.terminal_swing_deg = swingDeg(end);
metrics.mean_swing_deg = mean(swingDeg);
metrics.final_altitude_m = result.payloadPosition(end, 3);
metrics.tension_balance_index = 1.0 / (1.0 + sqrt(variance) / max(meanTension, eps));
metrics.vehicle_saturation_rate = mean(result.vehicleThrustRatio(:) >= 0.999);
metrics.peak_vehicle_thrust_ratio = max(result.vehicleThrustRatio(:));
metrics.mean_vehicle_thrust_ratio = mean(result.vehicleThrustRatio(:));
metrics.vehicle_saturation_duration_s = sum(any(result.vehicleThrustRatio >= 0.999, 2)) * localSampleTime(result);
metrics.energy_proxy_total = sum(result.energyProxy);
metrics.min_formation_spacing_m = min(result.formationSpacingM);
metrics.min_tension_n = min(flatTensions);
metrics.max_tension_n = max(flatTensions);
metrics.max_tension_slew_nps = localMaxTensionSlew(result);
metrics.retension_event_count = localRetensionEventCount(result, scenario);
metrics.tension_violation_count = localTensionViolationCount(result, scenario);
metrics.max_cable_length_error_m = localMaxCableLengthError(result, scenario);
metrics.rms_cable_length_error_m = localRmsCableLengthError(result, scenario);
metrics.settling_time_s = localSettlingTime(result.time, positionError);
metrics.max_vehicle_attitude_error_deg = localMaxVehicleAttitudeError(result);
metrics.max_vehicle_body_rate_rads = localMaxVehicleBodyRate(result);
metrics.max_uav_attitude_error_deg = metrics.max_vehicle_attitude_error_deg;
metrics.max_uav_body_rate_rads = metrics.max_vehicle_body_rate_rads;
metrics.max_uav_tilt_deg = localMaxUavTiltDeg(result);
metrics.max_uav_position_setpoint_error_m = localMaxUavPositionSetpointError(result);
metrics.rms_uav_position_setpoint_error_m = localRmsUavPositionSetpointError(result);
metrics.max_uav_accel_mps2 = localMaxUavAccel(result);
metrics.max_uav_jerk_mps3 = localMaxUavJerk(result);
metrics.uav_cable_feedforward_residual_rms_n = localCableFeedforwardResidualRms(result);
metrics.uav_thrust_command_rate_nps = localMaxUavThrustCommandRate(result);
metrics.uav_thrust_saturation_ratio = localUavThrustSaturationRatio(result);
metrics.uav_safety_limited_ratio = localLogicalFieldRatio(result, 'uavSafetyLimited');
metrics.uav_emergency_hold_ratio = localLogicalFieldRatio(result, 'uavEmergencyHoldActive');
metrics.min_uav_separation_m = localMinUavSeparation(result);
metrics.min_uav_payload_clearance_m = localMinUavPayloadClearance(result);
metrics.cable_tension_saturation_duration_s = localTensionSaturationDuration(result, scenario);
metrics.min_obstacle_clearance_m = localMinObstacleClearance(result);
metrics.reference_complete_time_s = localNumericResultField(result, 'referenceCompleteTimeS', result.time(end));
metrics.terminal_settled = localLogicalResultField(result, 'terminalSettled');
metrics.terminal_settle_time_s = localNumericResultField(result, 'terminalSettleTimeS', NaN);
metrics.max_payload_attitude_deg = localMaxPayloadAttitude(result);
metrics.max_payload_prelimit_attitude_deg = localMaxPayloadPrelimitAttitude(result);
metrics.payload_attitude_limit_active_ratio = localLogicalFieldRatio(result, 'payloadAttitudeLimitActive');
metrics.max_payload_yaw_rate_rads = localMaxPayloadYawRate(result);
metrics.final_payload_yaw_error_deg = localFinalPayloadYawErrorDeg(result, scenario);
metrics.final_payload_error_m = localFinalPayloadError(result);
metrics.max_lateral_error_m = localMaxLateralError(result);
metrics.tension_residual_rms_n = localTensionResidualRms(result);
metrics.payload_placed = double(localPayloadPlaced(result, scenario));
metrics.uav_landed = double(localUavLanded(result, scenario));
metrics.mission_completed = double(localMissionCompleted(result, scenario, metrics));
metrics.fault_resilient_completion = localFaultResilientCompletion(result, scenario, metrics);
metrics.disturbance_recovery_time_s = 0.0;

if isfield(scenario.disturbance, 'gust_schedule') && ~isempty(scenario.disturbance.gust_schedule)
    target = metrics.max_swing_deg * 0.35;
    gusts = scenario.disturbance.gust_schedule;
    if iscell(gusts)
        gusts = [gusts{:}];
    end
    lastGustEnd = max([gusts.t_end_s]);
    index = find(result.time >= lastGustEnd & swingDeg <= target, 1, 'first');
    if ~isempty(index)
        metrics.disturbance_recovery_time_s = result.time(index);
    end
end

function value = localMaxVehicleAttitudeError(result)
value = 0.0;
if isfield(result, 'uavAttitudeErrorRad') && ~isempty(result.uavAttitudeErrorRad)
    value = max(abs(result.uavAttitudeErrorRad(:))) * 180 / pi;
elseif isfield(result, 'vehicleAttitudeErrorRad') && ~isempty(result.vehicleAttitudeErrorRad)
    value = max(abs(result.vehicleAttitudeErrorRad(:))) * 180 / pi;
end
end

function value = localMaxVehicleBodyRate(result)
value = 0.0;
if isfield(result, 'uavBodyRateRadS') && ~isempty(result.uavBodyRateRadS)
    value = max(abs(result.uavBodyRateRadS(:)));
elseif isfield(result, 'vehicleBodyRateRadS') && ~isempty(result.vehicleBodyRateRadS)
    value = max(abs(result.vehicleBodyRateRadS(:)));
end
end

function value = localMaxUavTiltDeg(result)
value = 0.0;
if isfield(result, 'uavEulerRad') && ~isempty(result.uavEulerRad)
    rollPitch = result.uavEulerRad(:, :, 1:2);
    value = max(abs(rollPitch(:))) * 180 / pi;
elseif isfield(result, 'vehicleEulerRad') && ~isempty(result.vehicleEulerRad)
    rollPitch = result.vehicleEulerRad(:, :, 1:2);
    value = max(abs(rollPitch(:))) * 180 / pi;
end
end

function value = localMaxUavPositionSetpointError(result)
errors = localUavPositionSetpointErrors(result);
if isempty(errors)
    value = 0.0;
else
    value = max(errors(:));
end
end

function value = localRmsUavPositionSetpointError(result)
errors = localUavPositionSetpointErrors(result);
if isempty(errors)
    value = 0.0;
else
    value = sqrt(mean(errors(:) .^ 2));
end
end

function errors = localUavPositionSetpointErrors(result)
errors = [];
if ~isfield(result, 'uavPosition') || ~isfield(result, 'uavPositionSetpoint') || ...
        isempty(result.uavPosition) || isempty(result.uavPositionSetpoint)
    return;
end
delta = result.uavPosition - result.uavPositionSetpoint;
if isfield(result, 'missionPhase') && ~isempty(result.missionPhase) && numel(result.missionPhase) == size(delta, 1)
    phase = string(result.missionPhase);
    transportMask = ~(phase == "uav_land" | phase == "complete");
    delta = delta(transportMask, :, :);
end
errors = vecnorm(delta, 2, 3);
end

function value = localMaxUavAccel(result)
value = 0.0;
if ~isfield(result, 'uavVelocity') || isempty(result.uavVelocity) || size(result.uavVelocity, 1) < 2
    return;
end
dt = max(localSampleTime(result), eps);
accel = diff(result.uavVelocity, 1, 1) ./ dt;
value = max(vecnorm(accel, 2, 3), [], 'all');
end

function value = localMaxUavJerk(result)
value = 0.0;
if ~isfield(result, 'uavVelocity') || isempty(result.uavVelocity) || size(result.uavVelocity, 1) < 3
    return;
end
dt = max(localSampleTime(result), eps);
accel = diff(result.uavVelocity, 1, 1) ./ dt;
jerk = diff(accel, 1, 1) ./ dt;
value = max(vecnorm(jerk, 2, 3), [], 'all');
end

function value = localCableFeedforwardResidualRms(result)
value = NaN;
if ~isfield(result, 'uavCableForceN') || ~isfield(result, 'uavCableForceFeedforwardN') || ...
        isempty(result.uavCableForceN) || isempty(result.uavCableForceFeedforwardN)
    return;
end
residual = result.uavCableForceN - result.uavCableForceFeedforwardN;
value = sqrt(mean(residual(:) .^ 2));
end

function value = localMaxUavThrustCommandRate(result)
value = 0.0;
if isfield(result, 'uavCommandedThrustN') && size(result.uavCommandedThrustN, 1) >= 2
    value = max(abs(diff(result.uavCommandedThrustN, 1, 1)), [], 'all') / max(localSampleTime(result), eps);
elseif isfield(result, 'vehicleCommandedThrustN') && size(result.vehicleCommandedThrustN, 1) >= 2
    value = max(abs(diff(result.vehicleCommandedThrustN, 1, 1)), [], 'all') / max(localSampleTime(result), eps);
end
end

function value = localUavThrustSaturationRatio(result)
value = 0.0;
if isfield(result, 'uavThrustSaturated') && ~isempty(result.uavThrustSaturated)
    value = mean(result.uavThrustSaturated(:));
elseif isfield(result, 'vehicleThrustSaturated') && ~isempty(result.vehicleThrustSaturated)
    value = mean(result.vehicleThrustSaturated(:));
elseif isfield(result, 'vehicleThrustRatio') && ~isempty(result.vehicleThrustRatio)
    value = mean(result.vehicleThrustRatio(:) >= 0.999);
end
end

function value = localLogicalFieldRatio(result, fieldName)
value = 0.0;
if isfield(result, fieldName) && ~isempty(result.(fieldName))
    value = mean(logical(result.(fieldName)(:)));
end
end

function value = localMinUavSeparation(result)
value = NaN;
if ~isfield(result, 'uavPosition') || isempty(result.uavPosition)
    return;
end
positions = result.uavPosition;
sampleCount = size(positions, 1);
uavCount = size(positions, 2);
value = inf;
for sampleIndex = 1:sampleCount
    frame = squeeze(positions(sampleIndex, :, :));
    for first = 1:uavCount
        for second = first + 1:uavCount
            value = min(value, norm(frame(first, :) - frame(second, :)));
        end
    end
end
end

function value = localMinUavPayloadClearance(result)
value = NaN;
if ~isfield(result, 'uavPosition') || ~isfield(result, 'payloadPosition') || isempty(result.uavPosition)
    return;
end
positions = result.uavPosition;
value = inf;
for sampleIndex = 1:size(positions, 1)
    frame = squeeze(positions(sampleIndex, :, :));
    payload = result.payloadPosition(sampleIndex, :);
    for uavIndex = 1:size(frame, 1)
        value = min(value, norm(frame(uavIndex, :) - payload));
    end
end
end

function value = localTensionSaturationDuration(result, scenario)
value = 0.0;
if isfield(result, 'tensions') && ~isempty(result.tensions)
    minTension = scenario.cables.min_tension_n;
    maxTension = scenario.cables.max_tension_n;
    tensions = result.tensions;
    mask = localTautSampleMask(result, scenario);
    if ~isempty(mask) && numel(mask) == size(tensions, 1)
        tensions = tensions(mask, :);
    end
    if minTension > 0
        saturated = any(tensions <= minTension + 1e-9 | tensions >= maxTension - 1e-9, 2);
    else
        saturated = any(tensions >= maxTension - 1e-9, 2);
    end
    value = sum(saturated) * localSampleTime(result);
end
end

function value = localMaxTensionSlew(result)
value = 0.0;
if ~isfield(result, 'tensions') || isempty(result.tensions) || size(result.tensions, 1) < 2
    return;
end
dt = max(localSampleTime(result), eps);
value = max(abs(diff(result.tensions, 1, 1)), [], 'all') ./ dt;
end

function count = localRetensionEventCount(result, scenario)
count = 0;
if ~isfield(result, 'tensions') || isempty(result.tensions) || size(result.tensions, 1) < 2
    return;
end
tensions = result.tensions;
mask = localTautSampleMask(result, scenario);
if ~isempty(mask) && numel(mask) == size(tensions, 1)
    tensions = tensions(mask, :);
end
if size(tensions, 1) < 2
    return;
end
maxTension = 100.0;
if isfield(scenario, 'cables') && isfield(scenario.cables, 'max_tension_n')
    maxTension = double(scenario.cables.max_tension_n);
end
lowThreshold = max(5.0, 0.02 .* maxTension);
highThreshold = max(50.0, 0.25 .* maxTension);
slewThreshold = localRetensionSlewThreshold(scenario);
dt = max(localSampleTime(result), eps);
wasSlack = tensions(1:end - 1, :) <= lowThreshold;
becameLoaded = tensions(2:end, :) >= highThreshold;
rapidReload = (tensions(2:end, :) - tensions(1:end - 1, :)) ./ dt >= slewThreshold;
count = sum(wasSlack(:) & becameLoaded(:) & rapidReload(:));
end

function value = localRetensionSlewThreshold(scenario)
value = 500.0;
if isfield(scenario, 'cables') && isfield(scenario.cables, 'retension_slew_threshold_nps')
    value = double(scenario.cables.retension_slew_threshold_nps);
end
end

function value = localMinObstacleClearance(result)
value = NaN;
if isfield(result, 'sceneObstacles') && ~isempty(result.sceneObstacles) && isfield(result, 'payloadPosition')
    points = result.payloadPosition;
    if isfield(result, 'vehiclePosition') && ~isempty(result.vehiclePosition)
        vehiclePoints = reshape(result.vehiclePosition, [], 3);
        points = [points; vehiclePoints];
    end
    value = fc_compute_obstacle_clearance(points, result.sceneObstacles);
end
end

function value = localNumericResultField(result, fieldName, defaultValue)
value = defaultValue;
if isfield(result, fieldName) && ~isempty(result.(fieldName))
    value = result.(fieldName);
end
end

function value = localLogicalResultField(result, fieldName)
value = false;
if isfield(result, fieldName) && ~isempty(result.(fieldName))
    value = logical(result.(fieldName));
end
end
end

function dt = localSampleTime(result)
if numel(result.time) >= 2
    dt = median(diff(result.time));
else
    dt = 0.0;
end
end

function count = localTensionViolationCount(result, scenario)
count = 0;
if ~isfield(result, 'tensions') || isempty(result.tensions)
    return;
end
tensions = result.tensions;
mask = localTautSampleMask(result, scenario);
if ~isempty(mask) && numel(mask) == size(tensions, 1)
    tensions = tensions(mask, :);
end
if isempty(tensions)
    return;
end
if isfield(scenario, 'cables')
    if isfield(scenario.cables, 'min_tension_n')
        minTension = scenario.cables.min_tension_n;
        if minTension > 0
            count = count + sum(tensions(:) < minTension - 1e-9);
        end
    end
    if isfield(scenario.cables, 'max_tension_n')
        count = count + sum(tensions(:) > scenario.cables.max_tension_n + 1e-9);
    end
end
end

function err = localMaxCableLengthError(result, scenario)
err = NaN;
if ~isfield(result, 'cableLengthsM') || isempty(result.cableLengthsM) || ...
        ~isfield(scenario, 'cables') || ~isfield(scenario.cables, 'length_m')
    return;
end
lengths = result.cableLengthsM;
mask = localTautSampleMask(result, scenario);
if ~isempty(mask) && numel(mask) == size(lengths, 1)
    lengths = lengths(mask, :);
end
if isempty(lengths)
    err = 0.0;
    return;
end
err = max(abs(lengths(:) - scenario.cables.length_m));
end

function err = localRmsCableLengthError(result, scenario)
err = NaN;
if ~isfield(result, 'cableLengthsM') || isempty(result.cableLengthsM) || ...
        ~isfield(scenario, 'cables') || ~isfield(scenario.cables, 'length_m')
    return;
end
lengths = result.cableLengthsM;
mask = localTautSampleMask(result, scenario);
if ~isempty(mask) && numel(mask) == size(lengths, 1)
    lengths = lengths(mask, :);
end
if isempty(lengths)
    err = 0.0;
    return;
end
lengthError = lengths(:) - scenario.cables.length_m;
err = sqrt(mean(lengthError .^ 2));
end

function settlingTime = localSettlingTime(time, positionError)
if isempty(time)
    settlingTime = 0.0;
    return;
end
threshold = max(0.1, 0.05 * max(positionError));
settlingTime = time(end);
for index = 1:numel(time)
    if all(positionError(index:end) <= threshold)
        settlingTime = time(index);
        return;
    end
end
end

function deg = localMaxPayloadAttitude(result)
if isfield(result, 'payloadEulerRad') && ~isempty(result.payloadEulerRad)
    wrappedEuler = localWrapAngle(result.payloadEulerRad(:, 1:2));
    deg = max(vecnorm(wrappedEuler, 2, 2)) * 180 / pi;
else
    deg = 0;
end
end

function deg = localMaxPayloadPrelimitAttitude(result)
if isfield(result, 'payloadEulerPreLimitRad') && ~isempty(result.payloadEulerPreLimitRad)
    wrappedEuler = localWrapAngle(result.payloadEulerPreLimitRad(:, 1:2));
    deg = max(vecnorm(wrappedEuler, 2, 2)) * 180 / pi;
else
    deg = localMaxPayloadAttitude(result);
end
end

function wrapped = localWrapAngle(angleValue)
wrapped = mod(angleValue + pi, 2 * pi) - pi;
end

function err = localFinalPayloadError(result)
if isfield(result, 'payloadPosition') && isfield(result, 'referencePosition')
    err = norm(result.payloadPosition(end, :) - result.referencePosition(end, :));
else
    err = NaN;
end
end

function err = localMaxLateralError(result)
if isfield(result, 'payloadPosition') && isfield(result, 'referencePosition')
    err = max(vecnorm(result.payloadPosition(:, 1:2) - result.referencePosition(:, 1:2), 2, 2));
else
    err = NaN;
end
end

function rms = localTensionResidualRms(result)
if isfield(result, 'tensionForceResidualN') && ~isempty(result.tensionForceResidualN)
    rms = sqrt(mean(result.tensionForceResidualN .^ 2));
else
    rms = NaN;
end
end

function value = localMaxPayloadYawRate(result)
value = NaN;
if isfield(result, 'payloadBodyRateRadS') && ~isempty(result.payloadBodyRateRadS)
    value = max(abs(result.payloadBodyRateRadS(:, 3)));
end
end

function value = localFinalPayloadYawErrorDeg(result, scenario)
value = NaN;
if isfield(result, 'payloadEulerRad') && ~isempty(result.payloadEulerRad)
    yawError = localWrapAngle(result.payloadEulerRad(end, 3) - localFinalReferenceYaw(scenario));
    value = abs(yawError) * 180 / pi;
end
end

function placed = localPayloadPlaced(result, scenario)
placed = false;
if ~isfield(result, 'payloadPosition') || isempty(result.payloadPosition) || ...
        ~isfield(scenario, 'reference') || ~isfield(scenario.reference, 'waypoints')
    return;
end
finalPayload = localFinalPayloadPosition(scenario);
tolerance = 0.15;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'payload_place_tolerance_m')
    tolerance = double(scenario.mission.landing.payload_place_tolerance_m);
end
payloadPosition = result.payloadPosition(end, :);
payloadVelocity = [0 0 0];
if size(result.payloadPosition, 1) >= 2
    dt = max(localSampleTime(result), eps);
    payloadVelocity = (result.payloadPosition(end, :) - result.payloadPosition(end - 1, :)) ./ dt;
end
rollPitch = [0 0];
if isfield(result, 'payloadEulerRad') && ~isempty(result.payloadEulerRad)
    rollPitch = result.payloadEulerRad(end, 1:2);
end
placed = norm(payloadPosition - finalPayload) <= tolerance && ...
    abs(payloadPosition(3) - localPayloadGroundHeight(scenario)) <= 0.03 && ...
    norm(payloadVelocity) <= 0.08 && ...
    norm(localWrapAngle(rollPitch)) <= 2 * pi / 180;
end

function landed = localUavLanded(result, scenario)
landed = false;
if ~localSlackLandingEnabled(scenario) || ~isfield(result, 'uavPosition') || isempty(result.uavPosition) || ...
        ~isfield(scenario, 'reference') || ~isfield(scenario.reference, 'waypoints')
    return;
end
targets = localUavLandingPositions(scenario);
tolerance = 0.08;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'uav_land_tolerance_m')
    tolerance = double(scenario.mission.landing.uav_land_tolerance_m);
end
positions = squeeze(result.uavPosition(end, :, :));
if size(positions, 1) == 1
    positions = reshape(positions, 1, 3);
end
if localLandInPlaceAfterRelease(scenario)
    altitude = localUavLandedAltitude(scenario);
    landed = all(abs(positions(:, 3) - altitude) <= 0.08);
    if isfield(result, 'uavVelocity') && ~isempty(result.uavVelocity)
        velocities = squeeze(result.uavVelocity(end, :, :));
        if size(velocities, 1) == 1
            velocities = reshape(velocities, 1, 3);
        end
        landed = landed && all(vecnorm(velocities, 2, 2) <= 0.10);
    end
    return;
end
landed = true;
for index = 1:size(positions, 1)
    landed = landed && norm(positions(index, :) - targets(index, :)) <= tolerance;
end
if isfield(result, 'uavVelocity') && ~isempty(result.uavVelocity)
    velocities = squeeze(result.uavVelocity(end, :, :));
    if size(velocities, 1) == 1
        velocities = reshape(velocities, 1, 3);
    end
    landed = landed && all(vecnorm(velocities, 2, 2) <= 0.10);
end
end

function enabled = localLandInPlaceAfterRelease(scenario)
enabled = false;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'uav_land_horizontal_mode')
    enabled = strcmp(char(string(scenario.mission.landing.uav_land_horizontal_mode)), 'in_place_after_release');
end
end

function completed = localMissionCompleted(result, scenario, metrics)
if localSlackLandingEnabled(scenario)
    completed = logical(metrics.terminal_settled) && ...
        logical(metrics.payload_placed) && logical(metrics.uav_landed);
else
    completed = logical(metrics.terminal_settled);
end
end

function value = localFaultResilientCompletion(~, scenario, metrics)
if localSlackLandingEnabled(scenario)
    value = double(logical(metrics.mission_completed));
else
    value = double(metrics.final_altitude_m > 0.8);
end
end

function mask = localTautSampleMask(result, scenario)
mask = [];
if ~localSlackLandingEnabled(scenario) || ~isfield(result, 'missionPhase') || isempty(result.missionPhase)
    return;
end
phase = string(result.missionPhase);
mask = ~(phase == "place_payload" | phase == "uav_land" | phase == "complete");
end

function enabled = localSlackLandingEnabled(scenario)
enabled = false;
if ~isfield(scenario, 'mission') || ~isfield(scenario.mission, 'landing') || ...
        ~isfield(scenario.mission.landing, 'mode')
    return;
end
enabled = strcmp(char(string(scenario.mission.landing.mode)), 'slack_cable_land_connected');
end

function position = localFinalPayloadPosition(scenario)
waypoints = scenario.reference.waypoints;
if iscell(waypoints)
    waypoints = cell2mat(waypoints);
end
position = reshape(double(waypoints(end, :)), 1, []);
position(3) = localPayloadGroundHeight(scenario);
end

function height = localPayloadGroundHeight(scenario)
height = 0.0;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'payload_ground_height_m')
    height = double(scenario.mission.landing.payload_ground_height_m);
end
end

function positions = localUavLandingPositions(scenario)
uavCount = scenario.vehicle.count;
finalPayload = localFinalPayloadPosition(scenario);
offsets = scenario.formation.anchors_body_m;
offsets(:, 3) = localUavLandedAltitude(scenario);
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'uav_touchdown_offsets_body_m')
    offsets = double(scenario.mission.landing.uav_touchdown_offsets_body_m);
end
if size(offsets, 1) ~= uavCount
    offsets = offsets(1:min(end, uavCount), :);
    if size(offsets, 1) < uavCount
        offsets = [offsets; zeros(uavCount - size(offsets, 1), 3)]; %#ok<AGROW>
    end
end
offsets = localRotateOffsetsYaw(offsets, localFinalReferenceYaw(scenario));
positions = finalPayload + offsets;
positions(:, 3) = offsets(:, 3);
end

function altitude = localUavLandedAltitude(scenario)
altitude = 0.03;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'uav_landed_altitude_m')
    altitude = double(scenario.mission.landing.uav_landed_altitude_m);
end
end

function yaw = localFinalReferenceYaw(scenario)
yaw = 0.0;
if ~isfield(scenario, 'reference')
    return;
end
referenceCfg = scenario.reference;
if isfield(referenceCfg, 'yaw_waypoints_rad') && ~isempty(referenceCfg.yaw_waypoints_rad)
    yawWaypoints = reshape(double(referenceCfg.yaw_waypoints_rad), [], 1);
    yaw = yawWaypoints(end);
    return;
end
if isfield(referenceCfg, 'heading_mode') && strcmp(char(string(referenceCfg.heading_mode)), 'spin')
    yawRate = 0.25;
    if isfield(referenceCfg, 'yaw_rate_rads')
        yawRate = referenceCfg.yaw_rate_rads;
    end
    totalDuration = 0.0;
    if isfield(referenceCfg, 'total_duration_s')
        totalDuration = referenceCfg.total_duration_s;
    end
    yaw = yawRate * totalDuration;
    return;
end
if isfield(referenceCfg, 'heading_mode') && strcmp(char(string(referenceCfg.heading_mode)), 'path_tangent') ...
        && isfield(referenceCfg, 'waypoints')
    waypoints = referenceCfg.waypoints;
    if iscell(waypoints)
        waypoints = cell2mat(waypoints);
    end
    if size(waypoints, 1) >= 2
        delta = waypoints(end, :) - waypoints(end - 1, :);
        if norm(delta(1:2)) > 1e-9
            yaw = atan2(delta(2), delta(1));
        end
    end
end
end

function offsets = localRotateOffsetsYaw(offsets, yaw)
cy = cos(yaw);
sy = sin(yaw);
rotation = [
    cy, -sy, 0
    sy, cy, 0
    0, 0, 1
];
offsets = (rotation * offsets')';
end
