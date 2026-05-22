function metrics = fc_complete_metrics(metrics, result, scenario)
%FC_COMPLETE_METRICS Backfill research metrics for legacy or mirror results.

if nargin < 1 || isempty(metrics)
    metrics = struct();
end

if ~isfield(metrics, 'final_payload_tracking_error_m') && ...
        isfield(result, 'payloadPosition') && isfield(result, 'referencePosition') && ...
        ~isempty(result.payloadPosition) && ~isempty(result.referencePosition)
    finalError = result.payloadPosition(end, :) - result.referencePosition(end, :);
    metrics.final_payload_tracking_error_m = norm(finalError, 2);
end

if isfield(result, 'vehicleThrustRatio') && ~isempty(result.vehicleThrustRatio)
    thrustValues = result.vehicleThrustRatio(:);
    if ~isfield(metrics, 'peak_vehicle_thrust_ratio')
        metrics.peak_vehicle_thrust_ratio = max(thrustValues);
    end
    if ~isfield(metrics, 'mean_vehicle_thrust_ratio')
        metrics.mean_vehicle_thrust_ratio = mean(thrustValues);
    end
    if ~isfield(metrics, 'vehicle_saturation_duration_s')
        saturatedByFrame = any(result.vehicleThrustRatio >= 0.999, 2);
        metrics.vehicle_saturation_duration_s = sum(saturatedByFrame) * localSampleTime(result, scenario);
    end
end

if isfield(result, 'tensions') && ~isempty(result.tensions)
    tensionValues = result.tensions(:);
    if ~isfield(metrics, 'min_tension_n')
        metrics.min_tension_n = min(tensionValues);
    end
    if ~isfield(metrics, 'max_tension_n')
        metrics.max_tension_n = max(tensionValues);
    end
    if ~isfield(metrics, 'max_tension_slew_nps')
        metrics.max_tension_slew_nps = localMaxTensionSlew(result, scenario);
    end
    if ~isfield(metrics, 'retension_event_count')
        metrics.retension_event_count = localRetensionEventCount(result, scenario);
    end
    if ~isfield(metrics, 'tension_violation_count')
        metrics.tension_violation_count = localTensionViolationCount(result.tensions, scenario);
    end
end
if isfield(result, 'cableLengthsM') && ~isempty(result.cableLengthsM) && ...
        isfield(scenario, 'cables') && isfield(scenario.cables, 'length_m')
    lengthError = result.cableLengthsM(:) - scenario.cables.length_m;
    if ~isfield(metrics, 'max_cable_length_error_m')
        metrics.max_cable_length_error_m = max(abs(lengthError));
    end
    if ~isfield(metrics, 'rms_cable_length_error_m')
        metrics.rms_cable_length_error_m = sqrt(mean(lengthError .^ 2));
    end
end

if ~isfield(metrics, 'settling_time_s') && ...
        isfield(result, 'time') && isfield(result, 'payloadPosition') && isfield(result, 'referencePosition')
    positionError = vecnorm(result.payloadPosition - result.referencePosition, 2, 2);
    metrics.settling_time_s = localSettlingTime(result.time, positionError);
end

if ~isfield(metrics, 'uav_thrust_saturation_ratio')
    if isfield(result, 'uavThrustSaturated') && ~isempty(result.uavThrustSaturated)
        metrics.uav_thrust_saturation_ratio = mean(logical(result.uavThrustSaturated(:)));
    elseif isfield(result, 'vehicleThrustRatio') && ~isempty(result.vehicleThrustRatio)
        metrics.uav_thrust_saturation_ratio = mean(result.vehicleThrustRatio(:) >= 0.999);
    else
        metrics.uav_thrust_saturation_ratio = NaN;
    end
end

if ~isfield(metrics, 'uav_safety_limited_ratio')
    metrics.uav_safety_limited_ratio = localLogicalFieldRatio(result, 'uavSafetyLimited');
end
if ~isfield(metrics, 'uav_emergency_hold_ratio')
    metrics.uav_emergency_hold_ratio = localLogicalFieldRatio(result, 'uavEmergencyHoldActive');
end
if ~isfield(metrics, 'min_uav_separation_m')
    metrics.min_uav_separation_m = localMinUavSeparation(result);
end
if ~isfield(metrics, 'min_uav_payload_clearance_m')
    metrics.min_uav_payload_clearance_m = localMinUavPayloadClearance(result);
end
if ~isfield(metrics, 'max_uav_attitude_error_deg')
    metrics.max_uav_attitude_error_deg = localMaxAbsField(result, 'uavAttitudeErrorRad') * 180 / pi;
end
if ~isfield(metrics, 'max_uav_body_rate_rads')
    metrics.max_uav_body_rate_rads = localMaxAbsField(result, 'uavBodyRateRadS');
end

if ~isfield(metrics, 'disturbance_recovery_time_s')
    metrics.disturbance_recovery_time_s = 0.0;
end

% New stability diagnostics backfill (Phase 2.5)
if ~isfield(metrics, 'max_payload_attitude_deg')
    if isfield(result, 'payloadEulerRad') && ~isempty(result.payloadEulerRad)
        wrappedEuler = localWrapAngle(result.payloadEulerRad(:, 1:2));
        metrics.max_payload_attitude_deg = max(vecnorm(wrappedEuler, 2, 2)) * 180 / pi;
    else
        metrics.max_payload_attitude_deg = NaN;
    end
end
if ~isfield(metrics, 'max_payload_prelimit_attitude_deg')
    if isfield(result, 'payloadEulerPreLimitRad') && ~isempty(result.payloadEulerPreLimitRad)
        wrappedEuler = localWrapAngle(result.payloadEulerPreLimitRad(:, 1:2));
        metrics.max_payload_prelimit_attitude_deg = max(vecnorm(wrappedEuler, 2, 2)) * 180 / pi;
    else
        metrics.max_payload_prelimit_attitude_deg = metrics.max_payload_attitude_deg;
    end
end
if ~isfield(metrics, 'payload_attitude_limit_active_ratio')
    metrics.payload_attitude_limit_active_ratio = localLogicalFieldRatio(result, 'payloadAttitudeLimitActive');
end
if ~isfield(metrics, 'final_payload_error_m')
    if isfield(result, 'payloadPosition') && isfield(result, 'referencePosition')
        metrics.final_payload_error_m = norm(result.payloadPosition(end, :) - result.referencePosition(end, :));
    else
        metrics.final_payload_error_m = NaN;
    end
end
if ~isfield(metrics, 'max_lateral_error_m')
    if isfield(result, 'payloadPosition') && isfield(result, 'referencePosition')
        metrics.max_lateral_error_m = max(vecnorm(result.payloadPosition(:, 1:2) - result.referencePosition(:, 1:2), 2, 2));
    else
        metrics.max_lateral_error_m = NaN;
    end
end
if ~isfield(metrics, 'tension_residual_rms_n')
    if isfield(result, 'tensionForceResidualN') && ~isempty(result.tensionForceResidualN)
        metrics.tension_residual_rms_n = sqrt(mean(result.tensionForceResidualN .^ 2));
    else
        metrics.tension_residual_rms_n = NaN;
    end
end
end

function dt = localSampleTime(result, scenario)
if isfield(result, 'time') && numel(result.time) >= 2
    dt = median(diff(result.time));
elseif nargin >= 2 && isfield(scenario, 'solver') && isfield(scenario.solver, 'dt_s')
    dt = scenario.solver.dt_s;
else
    dt = 0.0;
end
end

function value = localLogicalFieldRatio(result, fieldName)
value = NaN;
if isfield(result, fieldName) && ~isempty(result.(fieldName))
    value = mean(logical(result.(fieldName)(:)));
end
end

function value = localMaxAbsField(result, fieldName)
value = NaN;
if isfield(result, fieldName) && ~isempty(result.(fieldName))
    value = max(abs(result.(fieldName)(:)));
end
end

function value = localMinUavSeparation(result)
value = NaN;
if ~isfield(result, 'uavPosition') || isempty(result.uavPosition)
    return;
end
positions = result.uavPosition;
value = inf;
for sampleIndex = 1:size(positions, 1)
    frame = squeeze(positions(sampleIndex, :, :));
    for first = 1:size(frame, 1)
        for second = first + 1:size(frame, 1)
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

function value = localMaxTensionSlew(result, scenario)
value = NaN;
if ~isfield(result, 'tensions') || isempty(result.tensions) || size(result.tensions, 1) < 2
    return;
end
dt = max(localSampleTime(result, scenario), eps);
value = max(abs(diff(result.tensions, 1, 1)), [], 'all') ./ dt;
end

function count = localRetensionEventCount(result, scenario)
count = NaN;
if ~isfield(result, 'tensions') || isempty(result.tensions) || size(result.tensions, 1) < 2
    return;
end
tensions = result.tensions;
maxTension = 100.0;
if isfield(scenario, 'cables') && isfield(scenario.cables, 'max_tension_n')
    maxTension = double(scenario.cables.max_tension_n);
end
lowThreshold = max(5.0, 0.02 .* maxTension);
highThreshold = max(50.0, 0.25 .* maxTension);
slewThreshold = 500.0;
if isfield(scenario, 'cables') && isfield(scenario.cables, 'retension_slew_threshold_nps')
    slewThreshold = double(scenario.cables.retension_slew_threshold_nps);
end
dt = max(localSampleTime(result, scenario), eps);
wasSlack = tensions(1:end - 1, :) <= lowThreshold;
becameLoaded = tensions(2:end, :) >= highThreshold;
rapidReload = (tensions(2:end, :) - tensions(1:end - 1, :)) ./ dt >= slewThreshold;
count = sum(wasSlack(:) & becameLoaded(:) & rapidReload(:));
end

function settlingTime = localSettlingTime(time, positionError)
if isempty(time) || isempty(positionError)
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

function wrapped = localWrapAngle(angleValue)
wrapped = mod(angleValue + pi, 2 * pi) - pi;
end
