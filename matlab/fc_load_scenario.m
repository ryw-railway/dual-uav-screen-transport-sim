function scenario = fc_load_scenario(configPath)
%FC_LOAD_SCENARIO Load scenario JSON and merge vehicle preset.

raw = jsondecode(fileread(configPath));
scenario = raw;

presetName = raw.vehicle.preset;
projectRoot = localFindProjectRoot(fileparts(configPath));
if isempty(projectRoot)
    projectRoot = localFindProjectRoot(fileparts(mfilename('fullpath')));
end

hasExpanded = localHasExpandedVehicleFields(raw.vehicle);
preset = struct();
presetFile = '';
if ~isempty(projectRoot)
    presetFile = fullfile(projectRoot, 'configs', 'presets', sprintf('vehicle_%s.json', presetName));
    if isfile(presetFile)
        preset = jsondecode(fileread(presetFile));
    end
end

if ~isempty(fieldnames(preset))
    presetFields = fieldnames(preset);
    for index = 1:numel(presetFields)
        fieldName = presetFields{index};
        if ~isfield(scenario.vehicle, fieldName)
            scenario.vehicle.(fieldName) = preset.(fieldName);
        end
    end
elseif ~hasExpanded
    if isempty(presetFile)
        presetFile = '<unresolved>';
    end
    error('fc_load_scenario:missingPreset', ...
        ['Unable to resolve vehicle preset "%s" for scenario "%s". ' ...
         'Tried preset path: %s. Use a scenario under configs/scenarios, ensure configs/presets exists, ' ...
         'or save an expanded temp scenario with full vehicle fields.'], ...
        presetName, configPath, presetFile);
end

scenario.vehicle.preset = raw.vehicle.preset;
scenario.vehicle.count = raw.vehicle.count;

scenario = fc_backfill_scenario_defaults(scenario);
end

function rootDir = localFindProjectRoot(startDir)
rootDir = '';
current = char(startDir);
while true
    if isfolder(fullfile(current, 'configs')) && isfolder(fullfile(current, 'matlab')) && isfolder(fullfile(current, 'python'))
        rootDir = current;
        return;
    end
    parent = fileparts(current);
    if strcmp(parent, current)
        return;
    end
    current = parent;
end
end

function tf = localHasExpandedVehicleFields(vehicle)
required = {
    'mass_kg'
    'inertia_kgm2'
    'max_total_thrust_n'
    'max_body_torque_nm'
    'actuator_time_constant_s'
    'drag_coeff_linear'
    'energy_proxy_gain'
};
tf = all(isfield(vehicle, required));
end
