function scenario = fc_backfill_scenario_defaults(scenario)
%FC_BACKFILL_SCENARIO_DEFAULTS Fill missing optional fields with safe defaults.

% --- payload.shape ---
if ~isfield(scenario.payload, 'shape') || isempty(scenario.payload.shape)
    if isfield(scenario.payload, 'size_m') && ~isempty(scenario.payload.size_m)
        scenario.payload.shape = 'box';
    else
        scenario.payload.shape = 'point';
    end
end

% --- payload.size_m (only backfill for box shape; point shape lets renderer infer) ---
if ~isfield(scenario.payload, 'size_m') || isempty(scenario.payload.size_m)
    if strcmp(scenario.payload.shape, 'box')
        attach = scenario.payload.attach_points_body_m;
        span = max(attach) - min(attach);
        scenario.payload.size_m = max(span + [0.1, 0.1, 0.1], [0.5, 0.5, 0.3]);
    end
end

% --- payload.flexible reserved interface for screen payloads ---
if strcmp(char(string(scenario.payload.shape)), 'screen_panel')
    if ~isfield(scenario.payload, 'flexible') || isempty(scenario.payload.flexible)
        scenario.payload.flexible = struct();
    end
    if ~isfield(scenario.payload.flexible, 'enabled') || isempty(scenario.payload.flexible.enabled)
        scenario.payload.flexible.enabled = false;
    end
    if ~isfield(scenario.payload.flexible, 'model') || isempty(scenario.payload.flexible.model)
        scenario.payload.flexible.model = 'reserved';
    end
end

% --- payload.center_of_mass_body_m ---
if ~isfield(scenario.payload, 'center_of_mass_body_m') || isempty(scenario.payload.center_of_mass_body_m)
    scenario.payload.center_of_mass_body_m = [0, 0, 0];
end

% --- payload.linear_damping ---
if ~isfield(scenario.payload, 'linear_damping') || isempty(scenario.payload.linear_damping)
    scenario.payload.linear_damping = [0.08, 0.08, 0.08];
end

% --- payload.angular_damping ---
if ~isfield(scenario.payload, 'angular_damping') || isempty(scenario.payload.angular_damping)
    scenario.payload.angular_damping = [0.12, 0.12, 0.10];
end

% --- vehicle.visual ---
if ~isfield(scenario.vehicle, 'visual')
    scenario.vehicle.visual = struct();
end
if ~isfield(scenario.vehicle.visual, 'radius_m') || isempty(scenario.vehicle.visual.radius_m)
    preset = lower(char(string(scenario.vehicle.preset)));
    if contains(preset, 'fc200')
        scenario.vehicle.visual.radius_m = 0.85;
    elseif contains(preset, 'fc100')
        scenario.vehicle.visual.radius_m = 0.70;
    else
        scenario.vehicle.visual.radius_m = 0.55;
    end
end

% --- vehicle.dynamics defaults (only if dynamics section already exists) ---
hasDynamics = isfield(scenario.vehicle, 'dynamics');
if ~hasDynamics
    scenario.vehicle.dynamics = struct();
end
% Only set restrictive limits if dynamics were explicitly configured
if hasDynamics
    if ~isfield(scenario.vehicle.dynamics, 'max_velocity_mps') || isempty(scenario.vehicle.dynamics.max_velocity_mps)
        scenario.vehicle.dynamics.max_velocity_mps = 4.0;
    end
    if ~isfield(scenario.vehicle.dynamics, 'max_accel_mps2') || isempty(scenario.vehicle.dynamics.max_accel_mps2)
        scenario.vehicle.dynamics.max_accel_mps2 = 2.5;
    end
end

% --- outputs ---
if ~isfield(scenario, 'outputs')
    scenario.outputs = struct();
end
if ~isfield(scenario.outputs, 'recent_trail_duration_s') || isempty(scenario.outputs.recent_trail_duration_s)
    scenario.outputs.recent_trail_duration_s = 2.0;
end
if ~isfield(scenario.outputs, 'playback_quality') || isempty(scenario.outputs.playback_quality)
    scenario.outputs.playback_quality = 'balanced';
end
if ~isfield(scenario.outputs, 'target_fps') || isempty(scenario.outputs.target_fps)
    scenario.outputs.target_fps = 25;
end

% --- scene ---
if ~isfield(scenario, 'scene')
    scenario.scene = struct('obstacles', {{}});
end
if ~isfield(scenario.scene, 'obstacles')
    scenario.scene.obstacles = {};
end
end
