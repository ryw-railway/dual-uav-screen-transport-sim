function diagnostics = fc_validate_scenario(scenario)
%FC_VALIDATE_SCENARIO Validate a cooperative transport scenario structure.

errors = {};
warnings = {};

requiredTopLevel = {'meta', 'vehicle', 'payload', 'cables', 'formation', ...
    'controller', 'disturbance', 'faults', 'solver', 'reference', 'outputs'};
for index = 1:numel(requiredTopLevel)
    fieldName = requiredTopLevel{index};
    if ~isfield(scenario, fieldName)
        errors{end + 1} = sprintf('Missing scenario.%s.', fieldName); %#ok<AGROW>
    end
end

if ~isempty(errors)
    error('fc_validate_scenario:invalidScenario', '%s', strjoin(errors, newline));
end

errors = [errors, localRequireField(scenario.vehicle, 'scenario.vehicle', 'preset')]; %#ok<AGROW>
errors = [errors, localRequireField(scenario.vehicle, 'scenario.vehicle', 'count')]; %#ok<AGROW>
errors = [errors, localRequireField(scenario.vehicle, 'scenario.vehicle', 'mass_kg')]; %#ok<AGROW>
errors = [errors, localRequireField(scenario.vehicle, 'scenario.vehicle', 'max_total_thrust_n')]; %#ok<AGROW>
if isfield(scenario.vehicle, 'count') && ~ismember(scenario.vehicle.count, [2, 4])
    errors{end + 1} = 'scenario.vehicle.count must be 2 or 4 for the supported cooperative transport platforms.';
end
if isfield(scenario.vehicle, 'preset') && isempty(char(string(scenario.vehicle.preset)))
    errors{end + 1} = 'scenario.vehicle.preset must be non-empty.';
end

errors = [errors, localRequirePositiveScalar(scenario.payload, 'scenario.payload', 'mass_kg')]; %#ok<AGROW>
errors = [errors, localRequireMatrixColumns(scenario.payload, 'scenario.payload', 'attach_points_body_m', 3)]; %#ok<AGROW>
if isfield(scenario.payload, 'attach_points_body_m')
    attachPoints = localNumericMatrix(scenario.payload.attach_points_body_m);
    if size(attachPoints, 1) ~= scenario.vehicle.count
        errors{end + 1} = 'scenario.payload.attach_points_body_m must contain one unique attachment point per UAV.'; %#ok<AGROW>
    elseif size(unique(attachPoints, 'rows'), 1) ~= size(attachPoints, 1)
        errors{end + 1} = 'scenario.payload.attach_points_body_m must not contain duplicate attachment points.'; %#ok<AGROW>
    end
end
if isfield(scenario.payload, 'shape') && any(strcmp(char(string(scenario.payload.shape)), {'box', 'screen_panel'}))
    errors = [errors, localRequireVectorLength(scenario.payload, 'scenario.payload', 'size_m', 3)]; %#ok<AGROW>
    if isfield(scenario.payload, 'size_m') && any(reshape(scenario.payload.size_m, 1, []) <= 0)
        errors{end + 1} = 'scenario.payload.size_m must contain positive payload dimensions.'; %#ok<AGROW>
    end
end
if isfield(scenario.payload, 'shape') && strcmp(char(string(scenario.payload.shape)), 'screen_panel')
    if ~isfield(scenario.payload, 'flexible') || ~isfield(scenario.payload.flexible, 'enabled')
        errors{end + 1} = 'scenario.payload.flexible.enabled must be present for screen_panel payloads.'; %#ok<AGROW>
    end
end
if isfield(scenario.payload, 'center_of_mass_body_m')
    errors = [errors, localRequireVectorLength(scenario.payload, 'scenario.payload', 'center_of_mass_body_m', 3)]; %#ok<AGROW>
end
if isfield(scenario.payload, 'angular_damping')
    if isnumeric(scenario.payload.angular_damping) && isscalar(scenario.payload.angular_damping)
        if scenario.payload.angular_damping < 0
            errors{end + 1} = 'scenario.payload.angular_damping must be non-negative.'; %#ok<AGROW>
        end
    else
        errors = [errors, localRequireVectorLength(scenario.payload, 'scenario.payload', 'angular_damping', 3)]; %#ok<AGROW>
    end
end
errors = [errors, localRequireOptionalPositiveVector(scenario.payload, ...
    'scenario.payload', 'max_attitude_rad', [1 2 3])]; %#ok<AGROW>
errors = [errors, localRequireOptionalPositiveVector(scenario.payload, ...
    'scenario.payload', 'max_body_rate_rads', [1 3])]; %#ok<AGROW>
errors = [errors, localRequirePositiveScalar(scenario.cables, 'scenario.cables', 'length_m')]; %#ok<AGROW>
errors = [errors, localRequirePositiveScalar(scenario.cables, 'scenario.cables', 'max_tension_n')]; %#ok<AGROW>
errors = [errors, localRequireField(scenario.cables, 'scenario.cables', 'min_tension_n')]; %#ok<AGROW>
if isfield(scenario.cables, 'min_tension_n') && isfield(scenario.cables, 'max_tension_n') && ...
        scenario.cables.min_tension_n >= scenario.cables.max_tension_n
    errors{end + 1} = 'scenario.cables.min_tension_n must be less than scenario.cables.max_tension_n.';
end

errors = [errors, localRequireMatrixColumns(scenario.formation, 'scenario.formation', 'anchors_body_m', 3)]; %#ok<AGROW>
if isfield(scenario.formation, 'anchors_body_m') && isfield(scenario.vehicle, 'count')
    anchors = localNumericMatrix(scenario.formation.anchors_body_m);
    if size(anchors, 1) ~= scenario.vehicle.count
        errors{end + 1} = 'scenario.formation.anchors_body_m must contain one formation anchor per UAV.'; %#ok<AGROW>
    end
end

if ~isfield(scenario.controller, 'gains')
    errors{end + 1} = 'Missing scenario.controller.gains.';
else
    gainFields = {'payload_position_kp', 'payload_position_kd', 'vehicle_position_kp', 'vehicle_position_kd'};
    for index = 1:numel(gainFields)
        errors = [errors, localRequireVectorLength(scenario.controller.gains, ...
            'scenario.controller.gains', gainFields{index}, 3)]; %#ok<AGROW>
    end
end
if isfield(scenario.controller, 'vehicle_tracking')
    vehicleTracking = char(string(scenario.controller.vehicle_tracking));
    allowedTracking = {'geometric_position', 'cascaded_6dof', 'px4_pid_like', 'px4_self_stabilized_load_transport'};
    if ~ismember(vehicleTracking, allowedTracking)
        warnings{end + 1} = sprintf('scenario.controller.vehicle_tracking "%s" is not a known built-in mode.', vehicleTracking); %#ok<AGROW>
    end
end

if isfield(scenario.vehicle, 'dynamics')
    dynamics = scenario.vehicle.dynamics;
    errors = [errors, localRequireOptionalPositiveScalar(dynamics, 'scenario.vehicle.dynamics', 'max_velocity_mps')]; %#ok<AGROW>
    errors = [errors, localRequireOptionalPositiveScalar(dynamics, 'scenario.vehicle.dynamics', 'max_accel_mps2')]; %#ok<AGROW>
    errors = [errors, localRequireOptionalPositiveScalar(dynamics, 'scenario.vehicle.dynamics', 'min_uav_separation_m')]; %#ok<AGROW>
    errors = [errors, localRequireOptionalPositiveScalar(dynamics, 'scenario.vehicle.dynamics', 'min_payload_clearance_m')]; %#ok<AGROW>
end
if isfield(scenario.vehicle, 'visual')
    errors = [errors, localRequireOptionalPositiveScalar(scenario.vehicle.visual, 'scenario.vehicle.visual', 'radius_m')]; %#ok<AGROW>
end

errors = [errors, localRequirePositiveScalar(scenario.solver, 'scenario.solver', 'dt_s')]; %#ok<AGROW>
errors = [errors, localRequireField(scenario.solver, 'scenario.solver', 't_start_s')]; %#ok<AGROW>
errors = [errors, localRequireField(scenario.solver, 'scenario.solver', 't_end_s')]; %#ok<AGROW>
if isfield(scenario.solver, 't_start_s') && isfield(scenario.solver, 't_end_s') && ...
        scenario.solver.t_end_s <= scenario.solver.t_start_s
    errors{end + 1} = 'scenario.solver.t_end_s must be greater than scenario.solver.t_start_s.';
end
if isfield(scenario.solver, 'integrator')
    integrator = lower(char(string(scenario.solver.integrator)));
    if ~ismember(integrator, {'euler', 'rk4'})
        errors{end + 1} = 'scenario.solver.integrator must be either "euler" or "rk4".';
    end
else
    warnings{end + 1} = 'scenario.solver.integrator is missing; defaulting to euler.';
end

errors = [errors, localRequireMatrixColumns(scenario.reference, 'scenario.reference', 'waypoints', 3)]; %#ok<AGROW>
errors = [errors, localRequireOptionalPositiveScalar(scenario.reference, 'scenario.reference', 'max_speed_mps')]; %#ok<AGROW>
errors = [errors, localRequireOptionalPositiveScalar(scenario.reference, 'scenario.reference', 'max_accel_mps2')]; %#ok<AGROW>
errors = [errors, localRequireOptionalPositiveScalar(scenario.reference, 'scenario.reference', 'max_jerk_mps3')]; %#ok<AGROW>
errors = [errors, localRequireOptionalPositiveScalar(scenario.reference, 'scenario.reference', 'corner_blend_fraction')]; %#ok<AGROW>
errors = [errors, localRequireOptionalPositiveScalar(scenario.reference, 'scenario.reference', 'turn_speed_scale')]; %#ok<AGROW>
if isfield(scenario.reference, 'waypoints')
    waypoints = localNumericMatrix(scenario.reference.waypoints);
    if size(waypoints, 1) < 1
        errors{end + 1} = 'scenario.reference.waypoints must contain at least one waypoint.';
    end
end
if isfield(scenario, 'outputs')
    errors = [errors, localRequireOptionalNonNegativeScalar(scenario.outputs, 'scenario.outputs', 'recent_trail_duration_s')]; %#ok<AGROW>
    errors = [errors, localRequireOptionalPositiveScalar(scenario.outputs, 'scenario.outputs', 'animation_max_frames')]; %#ok<AGROW>
    errors = [errors, localRequireOptionalPositiveScalar(scenario.outputs, 'scenario.outputs', 'animation_delay_s')]; %#ok<AGROW>
end
if isfield(scenario.solver, 'max_t_end_s')
    errors = [errors, localRequireOptionalPositiveScalar(scenario.solver, 'scenario.solver', 'max_t_end_s')]; %#ok<AGROW>
end
errors = [errors, localRequireOptionalPositiveScalar(scenario.solver, 'scenario.solver', 'terminal_position_tolerance_m')]; %#ok<AGROW>
errors = [errors, localRequireOptionalPositiveScalar(scenario.solver, 'scenario.solver', 'terminal_speed_tolerance_mps')]; %#ok<AGROW>
errors = [errors, localRequireOptionalPositiveScalar(scenario.solver, 'scenario.solver', 'terminal_attitude_tolerance_rad')]; %#ok<AGROW>
errors = [errors, localRequireOptionalNonNegativeScalar(scenario.solver, 'scenario.solver', 'terminal_hold_s')]; %#ok<AGROW>
if isfield(scenario.solver, 'stop_condition')
    stopCondition = lower(char(string(scenario.solver.stop_condition)));
    if ~ismember(stopCondition, {'fixed_time', 'payload_settled_at_final'})
        errors{end + 1} = 'scenario.solver.stop_condition must be "fixed_time" or "payload_settled_at_final".';
    end
end

if isfield(scenario.faults, 'events') && ~isempty(scenario.faults.events)
    events = localStructArray(scenario.faults.events);
    for index = 1:numel(events)
        eventPrefix = sprintf('scenario.faults.events(%d)', index);
        event = events(index);
        errors = [errors, localRequireField(event, eventPrefix, 'type')]; %#ok<AGROW>
        errors = [errors, localRequireField(event, eventPrefix, 'vehicle_index')]; %#ok<AGROW>
        errors = [errors, localRequireField(event, eventPrefix, 't_start_s')]; %#ok<AGROW>
        errors = [errors, localRequireField(event, eventPrefix, 't_end_s')]; %#ok<AGROW>
        errors = [errors, localRequireField(event, eventPrefix, 'scale')]; %#ok<AGROW>
        if isfield(event, 'vehicle_index') && (event.vehicle_index < 1 || event.vehicle_index > scenario.vehicle.count)
            errors{end + 1} = sprintf('%s.vehicle_index must be between 1 and scenario.vehicle.count.', eventPrefix);
        end
        if isfield(event, 't_start_s') && isfield(event, 't_end_s') && event.t_end_s < event.t_start_s
            errors{end + 1} = sprintf('%s.t_end_s must be greater than or equal to t_start_s.', eventPrefix);
        end
        if isfield(event, 'scale') && (event.scale <= 0 || event.scale > 1)
            errors{end + 1} = sprintf('%s.scale must be in the range (0, 1].', eventPrefix);
        end
    end
end

if ~isempty(errors)
    error('fc_validate_scenario:invalidScenario', '%s', strjoin(errors, newline));
end

diagnostics = struct();
diagnostics.warnings = warnings;
diagnostics.checked_at = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
end

function errors = localRequireField(inputStruct, prefix, fieldName)
errors = {};
if ~isfield(inputStruct, fieldName)
    errors{1} = sprintf('Missing %s.%s.', prefix, fieldName);
end
end

function errors = localRequirePositiveScalar(inputStruct, prefix, fieldName)
errors = localRequireField(inputStruct, prefix, fieldName);
if isempty(errors)
    value = inputStruct.(fieldName);
    if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || value <= 0
        errors{1} = sprintf('%s.%s must be a positive finite scalar.', prefix, fieldName);
    end
end
end

function errors = localRequireOptionalPositiveScalar(inputStruct, prefix, fieldName)
errors = {};
if isfield(inputStruct, fieldName)
    value = inputStruct.(fieldName);
    if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || value <= 0
        errors{1} = sprintf('%s.%s must be a positive finite scalar when provided.', prefix, fieldName);
    end
end
end

function errors = localRequireOptionalNonNegativeScalar(inputStruct, prefix, fieldName)
errors = {};
if isfield(inputStruct, fieldName)
    value = inputStruct.(fieldName);
    if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || value < 0
        errors{1} = sprintf('%s.%s must be a non-negative finite scalar when provided.', prefix, fieldName);
    end
end
end

function errors = localRequireOptionalPositiveVector(inputStruct, prefix, fieldName, allowedLengths)
errors = {};
if isfield(inputStruct, fieldName)
    value = inputStruct.(fieldName);
    if ~isnumeric(value) || ~ismember(numel(value), allowedLengths) || any(~isfinite(value(:))) || any(value(:) <= 0)
        allowedText = strjoin(string(allowedLengths), ', ');
        errors{1} = sprintf('%s.%s must be a positive finite numeric vector with length %s when provided.', ...
            prefix, fieldName, allowedText);
    end
end
end

function errors = localRequireVectorLength(inputStruct, prefix, fieldName, expectedLength)
errors = localRequireField(inputStruct, prefix, fieldName);
if isempty(errors)
    value = inputStruct.(fieldName);
    if ~isnumeric(value) || numel(value) ~= expectedLength || any(~isfinite(value(:)))
        errors{1} = sprintf('%s.%s must be a numeric vector with %d elements.', prefix, fieldName, expectedLength);
    end
end
end

function errors = localRequireMatrixColumns(inputStruct, prefix, fieldName, expectedColumns)
errors = localRequireField(inputStruct, prefix, fieldName);
if isempty(errors)
    value = localNumericMatrix(inputStruct.(fieldName));
    if ~isnumeric(value) || size(value, 2) ~= expectedColumns || any(~isfinite(value(:)))
        errors{1} = sprintf('%s.%s must be a numeric matrix with %d columns.', prefix, fieldName, expectedColumns);
    end
end
end

function matrix = localNumericMatrix(value)
if iscell(value)
    matrix = cell2mat(value);
else
    matrix = value;
end
end

function events = localStructArray(value)
if iscell(value)
    events = [value{:}];
else
    events = value;
end
end
