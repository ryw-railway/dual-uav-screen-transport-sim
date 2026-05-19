function catalog = fc_scenario_catalog(scenariosDir)
%FC_SCENARIO_CATALOG Scan and sort scenario JSONs by priority.
%   catalog = fc_scenario_catalog(scenariosDir) returns a struct array
%   with fields: file_name, display_name, role, status, recommended,
%   preset_family, payload_mass_kg, description.
%
%   Sorted by: recommended (true first) → role priority →
%   display_name (alphabetical).

files = dir(fullfile(scenariosDir, '*.json'));
if isempty(files)
    catalog = struct('file_name', {}, 'display_name', {}, 'role', {}, ...
        'status', {}, 'recommended', {}, 'preset_family', {}, ...
        'payload_mass_kg', {}, 'description', {});
    return;
end

nFiles = numel(files);
entries = cell(nFiles, 1);

for idx = 1:nFiles
    try
        raw = fileread(fullfile(files(idx).folder, files(idx).name));
        data = jsondecode(raw);
    catch
        continue;
    end

    entry = struct();
    entry.file_name = files(idx).name;

    if isfield(data, 'meta')
        entry.display_name = localMetaString(data.meta, 'display_name', data.meta.name);
        entry.role = localMetaRole(data.meta);
        entry.status = localMetaString(data.meta, 'status', 'current');
        entry.recommended = localMetaBool(data.meta, 'recommended', false);
        entry.preset_family = localMetaString(data.meta, 'preset_family', '');
        entry.description = localMetaString(data.meta, 'description', '');
    else
        entry.display_name = files(idx).name;
        entry.role = localHeuristicRole(files(idx).name);
        entry.status = 'current';
        entry.recommended = false;
        entry.preset_family = '';
        entry.description = '';
    end

    if isfield(data, 'payload') && isfield(data.payload, 'mass_kg')
        entry.payload_mass_kg = data.payload.mass_kg;
    else
        entry.payload_mass_kg = NaN;
    end

    entries{idx} = entry;
end

entries = entries(~cellfun(@isempty, entries));
if isempty(entries)
    catalog = struct('file_name', {}, 'display_name', {}, 'role', {}, ...
        'status', {}, 'recommended', {}, 'preset_family', {}, ...
        'payload_mass_kg', {}, 'description', {});
    return;
end

catalog = vertcat(entries{:});

% Sort by: recommended first, then role priority, then display_name
roleOrder = struct('primary_demo', 1, 'baseline', 2, 'scenario_test', 3, ...
    'fault_study', 4, 'legacy', 5);

sortKeys = zeros(numel(catalog), 2);
for idx = 1:numel(catalog)
    sortKeys(idx, 1) = ~catalog(idx).recommended;  % 0 for true (first)
    if isfield(roleOrder, catalog(idx).role)
        sortKeys(idx, 2) = roleOrder.(catalog(idx).role);
    else
        sortKeys(idx, 2) = 9;
    end
end
[~, order] = sortrows(sortKeys);
catalog = catalog(order);
end

function value = localMetaString(meta, field, default)
    if isfield(meta, field) && ~isempty(meta.(field))
        value = char(string(meta.(field)));
    else
        value = char(string(default));
    end
end

function value = localMetaBool(meta, field, default)
    if isfield(meta, field) && ~isempty(meta.(field))
        value = logical(meta.(field));
    else
        value = logical(default);
    end
end

function role = localMetaRole(meta)
    validRoles = {'primary_demo', 'baseline', 'scenario_test', 'fault_study', 'legacy'};
    if isfield(meta, 'role') && ~isempty(meta.role)
        role = char(string(meta.role));
        if ismember(role, validRoles)
            return;
        end
    end
    name = char(string(meta.name));
    role = localHeuristicRole(name);
end

function role = localHeuristicRole(name)
    name = lower(char(string(name)));
    if contains(name, {'fault', 'derate'})
        role = 'fault_study';
    elseif contains(name, {'hover', 'lift'})
        role = 'baseline';
    elseif contains(name, 'turn')
        role = 'baseline';
    else
        role = 'scenario_test';
    end
end
