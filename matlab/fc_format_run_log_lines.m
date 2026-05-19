function lines = fc_format_run_log_lines(result, scenario, outputDir, solverMode)
%FC_FORMAT_RUN_LOG_LINES Format App-safe run log text.

metrics = fc_complete_metrics(result.metrics, result, scenario);
integrator = 'unknown';
if isfield(scenario, 'solver') && isfield(scenario.solver, 'integrator')
    integrator = char(string(scenario.solver.integrator));
end

lines = {
    'Simulation complete.'
    sprintf('scenario: %s', char(string(scenario.meta.name)))
    sprintf('solver_mode: %s', char(string(solverMode)))
    sprintf('integrator: %s', integrator)
    sprintf('reference_complete_time_s: %.3f', localResultScalar(result, 'referenceCompleteTimeS'))
    sprintf('terminal_settled: %s', localLogicalText(localResultLogical(result, 'terminalSettled')))
    sprintf('terminal_settle_time_s: %.3f', localResultScalar(result, 'terminalSettleTimeS'))
    sprintf('terminal_reason: %s', localResultText(result, 'terminalReason'))
    sprintf('self_stabilize_enabled: %s', localLogicalText(fc_controller_self_stabilize_enabled(scenario)))
    sprintf('control_modes: %s', localControlModes(result))
    sprintf('output_dir: %s', outputDir)
    sprintf('rms_payload_tracking_error_m: %.4f', localMetric(metrics, 'rms_payload_tracking_error_m'))
    sprintf('max_swing_deg: %.4f', localMetric(metrics, 'max_swing_deg'))
    sprintf('peak_vehicle_thrust_ratio: %.4f', localMetric(metrics, 'peak_vehicle_thrust_ratio'))
    sprintf('uav_thrust_saturation_ratio: %.4f', localMetric(metrics, 'uav_thrust_saturation_ratio'))
    sprintf('max_uav_attitude_error_deg: %.4f', localMetric(metrics, 'max_uav_attitude_error_deg'))
    sprintf('max_uav_body_rate_rads: %.4f', localMetric(metrics, 'max_uav_body_rate_rads'))
    sprintf('min_uav_separation_m: %.4f', localMetric(metrics, 'min_uav_separation_m'))
    sprintf('min_uav_payload_clearance_m: %.4f', localMetric(metrics, 'min_uav_payload_clearance_m'))
    sprintf('uav_safety_limited_ratio: %.4f', localMetric(metrics, 'uav_safety_limited_ratio'))
    sprintf('uav_emergency_hold_ratio: %.4f', localMetric(metrics, 'uav_emergency_hold_ratio'))
    sprintf('tension_balance_index: %.4f', localMetric(metrics, 'tension_balance_index'))
};
end

function value = localMetric(metrics, fieldName)
if isfield(metrics, fieldName) && isnumeric(metrics.(fieldName)) && isscalar(metrics.(fieldName))
    value = metrics.(fieldName);
else
    value = NaN;
end
end

function text = localLogicalText(value)
if value
    text = 'true';
else
    text = 'false';
end
end

function text = localControlModes(result)
text = 'unknown';
if ~isfield(result, 'uavControlMode') || isempty(result.uavControlMode)
    return;
end
modes = unique(result.uavControlMode(:));
modes = modes(strlength(modes) > 0);
if ~isempty(modes)
    text = strjoin(cellstr(modes), ', ');
end
end

function value = localResultScalar(result, fieldName)
value = NaN;
if isfield(result, fieldName) && isnumeric(result.(fieldName)) && isscalar(result.(fieldName))
    value = result.(fieldName);
end
end

function value = localResultLogical(result, fieldName)
value = false;
if isfield(result, fieldName) && ~isempty(result.(fieldName))
    value = logical(result.(fieldName));
end
end

function text = localResultText(result, fieldName)
text = 'unknown';
if isfield(result, fieldName) && ~isempty(result.(fieldName))
    text = char(string(result.(fieldName)));
end
end
