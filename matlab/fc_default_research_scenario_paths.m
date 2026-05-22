function scenarioPaths = fc_default_research_scenario_paths(rootDir)
%FC_DEFAULT_RESEARCH_SCENARIO_PATHS Return default research-suite scenario paths.

if nargin < 1 || isempty(rootDir)
    rootDir = fileparts(fileparts(mfilename('fullpath')));
end

scenarioPaths = {};

scenariosDir = fullfile(rootDir, 'configs', 'scenarios');
if ~isfolder(scenariosDir)
    return;
end

catalog = fc_scenario_catalog(scenariosDir);

% Exclude legacy, calibration-only, and fault-study scenarios from default research suite.
active = catalog(strcmp({catalog.status}, 'current') & ...
                 ~strcmp({catalog.role}, 'fault_study'));
if isempty(active)
    active = catalog;
end

scenarioPaths = cellfun(@(f) fullfile(scenariosDir, f), ...
    {active.file_name}', 'UniformOutput', false);
end
