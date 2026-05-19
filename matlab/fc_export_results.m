function fc_export_results(result, scenario, outputDir)
%FC_EXPORT_RESULTS Export simulation results for downstream analysis.

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

figDir = fullfile(outputDir, 'figures');
if ~exist(figDir, 'dir')
    mkdir(figDir);
end

desiredPosition = localDesiredPosition(result);

T = table( ...
    result.time, ...
    result.payloadPosition(:, 1), result.payloadPosition(:, 2), result.payloadPosition(:, 3), ...
    desiredPosition(:, 1), desiredPosition(:, 2), desiredPosition(:, 3), ...
    result.swingAngleRad, ...
    result.vehicleThrustRatio(:, 1), result.vehicleThrustRatio(:, 2), result.vehicleThrustRatio(:, 3), result.vehicleThrustRatio(:, 4), ...
    result.tensions(:, 1), result.tensions(:, 2), result.tensions(:, 3), result.tensions(:, 4), ...
    result.formationSpacingM, ...
    result.energyProxy, ...
    'VariableNames', {
        'time_s', ...
        'payload_x_m', 'payload_y_m', 'payload_z_m', ...
        'reference_x_m', 'reference_y_m', 'reference_z_m', ...
        'swing_angle_rad', ...
        'thrust_ratio_v1', 'thrust_ratio_v2', 'thrust_ratio_v3', 'thrust_ratio_v4', ...
        'tension_v1_n', 'tension_v2_n', 'tension_v3_n', 'tension_v4_n', ...
        'formation_spacing_m', 'energy_proxy'
    });

T.payload_tracking_error_m = vecnorm(result.payloadPosition - desiredPosition, 2, 2);
T.desired_x_m = desiredPosition(:, 1);
T.desired_y_m = desiredPosition(:, 2);
T.desired_z_m = desiredPosition(:, 3);
T.payload_com_x_m = result.payloadPosition(:, 1);
T.payload_com_y_m = result.payloadPosition(:, 2);
T.payload_com_z_m = result.payloadPosition(:, 3);
if isfield(result, 'payloadEulerRad') && ~isempty(result.payloadEulerRad)
    T.payload_roll_rad = result.payloadEulerRad(:, 1);
    T.payload_pitch_rad = result.payloadEulerRad(:, 2);
    T.payload_yaw_rad = result.payloadEulerRad(:, 3);
end
if isfield(result, 'payloadBodyRateRadS') && ~isempty(result.payloadBodyRateRadS)
    T.payload_body_rate_x_rads = result.payloadBodyRateRadS(:, 1);
    T.payload_body_rate_y_rads = result.payloadBodyRateRadS(:, 2);
    T.payload_body_rate_z_rads = result.payloadBodyRateRadS(:, 3);
end
uavPosition = localResultField(result, 'uavPosition', 'vehiclePosition');
uavEuler = localResultField(result, 'uavEulerRad', 'vehicleEulerRad');
uavPositionSetpoint = localResultField(result, 'uavPositionSetpoint', 'vehiclePositionSetpoint');
uavVelocitySetpoint = localResultField(result, 'uavVelocitySetpoint', 'vehicleVelocitySetpoint');
uavAttitudeSetpoint = localResultField(result, 'uavAttitudeSetpoint', 'vehicleAttitudeSetpoint');
if ~isempty(uavPosition)
    for uavIndex = 1:size(uavPosition, 2)
        T.(sprintf('uav%d_x_m', uavIndex)) = squeeze(uavPosition(:, uavIndex, 1));
        T.(sprintf('uav%d_y_m', uavIndex)) = squeeze(uavPosition(:, uavIndex, 2));
        T.(sprintf('uav%d_z_m', uavIndex)) = squeeze(uavPosition(:, uavIndex, 3));
    end
end
if ~isempty(uavEuler)
    for uavIndex = 1:size(uavEuler, 2)
        T.(sprintf('uav%d_roll_rad', uavIndex)) = squeeze(uavEuler(:, uavIndex, 1));
        T.(sprintf('uav%d_pitch_rad', uavIndex)) = squeeze(uavEuler(:, uavIndex, 2));
        T.(sprintf('uav%d_yaw_rad', uavIndex)) = squeeze(uavEuler(:, uavIndex, 3));
    end
end
if ~isempty(uavPositionSetpoint)
    for uavIndex = 1:size(uavPositionSetpoint, 2)
        T.(sprintf('uav%d_position_sp_x_m', uavIndex)) = squeeze(uavPositionSetpoint(:, uavIndex, 1));
        T.(sprintf('uav%d_position_sp_y_m', uavIndex)) = squeeze(uavPositionSetpoint(:, uavIndex, 2));
        T.(sprintf('uav%d_position_sp_z_m', uavIndex)) = squeeze(uavPositionSetpoint(:, uavIndex, 3));
    end
end
if ~isempty(uavVelocitySetpoint)
    for uavIndex = 1:size(uavVelocitySetpoint, 2)
        T.(sprintf('uav%d_velocity_sp_x_mps', uavIndex)) = squeeze(uavVelocitySetpoint(:, uavIndex, 1));
        T.(sprintf('uav%d_velocity_sp_y_mps', uavIndex)) = squeeze(uavVelocitySetpoint(:, uavIndex, 2));
        T.(sprintf('uav%d_velocity_sp_z_mps', uavIndex)) = squeeze(uavVelocitySetpoint(:, uavIndex, 3));
    end
end
if ~isempty(uavAttitudeSetpoint)
    for uavIndex = 1:size(uavAttitudeSetpoint, 2)
        T.(sprintf('uav%d_roll_sp_rad', uavIndex)) = squeeze(uavAttitudeSetpoint(:, uavIndex, 1));
        T.(sprintf('uav%d_pitch_sp_rad', uavIndex)) = squeeze(uavAttitudeSetpoint(:, uavIndex, 2));
        T.(sprintf('uav%d_yaw_sp_rad', uavIndex)) = squeeze(uavAttitudeSetpoint(:, uavIndex, 3));
    end
end
if isfield(result, 'uavControlMode') && ~isempty(result.uavControlMode)
    for uavIndex = 1:size(result.uavControlMode, 2)
        T.(sprintf('uav%d_control_mode', uavIndex)) = result.uavControlMode(:, uavIndex);
    end
end
if isfield(result, 'uavSafetyLimited') && ~isempty(result.uavSafetyLimited)
    for uavIndex = 1:size(result.uavSafetyLimited, 2)
        T.(sprintf('uav%d_safety_limited', uavIndex)) = result.uavSafetyLimited(:, uavIndex);
    end
end
if isfield(result, 'tensions') && ~isempty(result.tensions)
    for uavIndex = 1:size(result.tensions, 2)
        T.(sprintf('uav%d_tension_n', uavIndex)) = result.tensions(:, uavIndex);
    end
end

writetable(T, fullfile(outputDir, 'timeseries.csv'));
save(fullfile(outputDir, 'timeseries.mat'), 'result', 'scenario');

fid = fopen(fullfile(outputDir, 'metrics.json'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s', jsonencode(result.metrics, PrettyPrint=true));
fclose(fid);

manifest = struct();
manifest.scenario = scenario.meta.name;
manifest.preset = scenario.vehicle.preset;
manifest.output_dir = outputDir;
manifest.metrics = result.metrics;

fid = fopen(fullfile(outputDir, 'run_manifest.json'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s', jsonencode(manifest, PrettyPrint=true));
fclose(fid);

fc_plot_results(result, scenario, figDir);
if isfield(scenario, 'outputs') && isfield(scenario.outputs, 'export_animation') && scenario.outputs.export_animation
    fc_export_animation(result, scenario, fullfile(outputDir, 'animation.gif'));
end
end

function value = localResultField(result, preferredField, fallbackField)
value = [];
if isfield(result, preferredField) && ~isempty(result.(preferredField))
    value = result.(preferredField);
elseif isfield(result, fallbackField) && ~isempty(result.(fallbackField))
    value = result.(fallbackField);
end
end

function desiredPosition = localDesiredPosition(result)
if isfield(result, 'desiredPosition') && ~isempty(result.desiredPosition)
    desiredPosition = result.desiredPosition;
else
    desiredPosition = result.referencePosition;
end
end
