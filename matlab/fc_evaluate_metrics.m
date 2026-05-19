function metrics = fc_evaluate_metrics(result, scenario)
%FC_EVALUATE_METRICS Compute paper-level metrics.

positionError = vecnorm(result.payloadPosition - result.referencePosition, 2, 2);
swingDeg = abs(result.swingAngleRad) * 180 / pi;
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
metrics.fault_resilient_completion = double(metrics.final_altitude_m > 0.8);
metrics.min_tension_n = min(flatTensions);
metrics.max_tension_n = max(flatTensions);
metrics.tension_violation_count = localTensionViolationCount(result.tensions, scenario);
metrics.settling_time_s = localSettlingTime(result.time, positionError);
metrics.max_vehicle_attitude_error_deg = localMaxVehicleAttitudeError(result);
metrics.max_vehicle_body_rate_rads = localMaxVehicleBodyRate(result);
metrics.max_uav_attitude_error_deg = metrics.max_vehicle_attitude_error_deg;
metrics.max_uav_body_rate_rads = metrics.max_vehicle_body_rate_rads;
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
metrics.final_payload_error_m = localFinalPayloadError(result);
metrics.max_lateral_error_m = localMaxLateralError(result);
metrics.tension_residual_rms_n = localTensionResidualRms(result);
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
    saturated = any(result.tensions <= minTension + 1e-9 | result.tensions >= maxTension - 1e-9, 2);
    value = sum(saturated) * localSampleTime(result);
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

function count = localTensionViolationCount(tensions, scenario)
count = 0;
if isfield(scenario, 'cables')
    if isfield(scenario.cables, 'min_tension_n')
        count = count + sum(tensions(:) < scenario.cables.min_tension_n - 1e-9);
    end
    if isfield(scenario.cables, 'max_tension_n')
        count = count + sum(tensions(:) > scenario.cables.max_tension_n + 1e-9);
    end
end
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
    deg = max(vecnorm(result.payloadEulerRad(:, 1:2), 2, 2)) * 180 / pi;
else
    deg = 0;
end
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