function suite = fc_run_research_suite(outputDir, options)
%FC_RUN_RESEARCH_SUITE Run the default research comparison matrix.

if nargin < 1 || isempty(outputDir)
    rootDir = fileparts(fileparts(mfilename('fullpath')));
    outputDir = fullfile(rootDir, 'outputs', 'research_suite');
end
if nargin < 2
    options = struct();
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
if ~isfield(options, 'scenario_paths') || isempty(options.scenario_paths)
    options.scenario_paths = fc_default_research_scenario_paths(rootDir);
end
if ~isfield(options, 'anti_swing_modes') || isempty(options.anti_swing_modes)
    options.anti_swing_modes = {'none', 'lqr', 'blf_like'};
end
if ~isfield(options, 'solver_mode') || isempty(options.solver_mode)
    options.solver_mode = 'matlab_local';
end
if ~isfield(options, 'export_animation')
    options.export_animation = false;
end

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end
scenarioDir = fullfile(outputDir, 'expanded_scenarios');
if ~exist(scenarioDir, 'dir')
    mkdir(scenarioDir);
end

matrixPaths = {};
for scenarioIndex = 1:numel(options.scenario_paths)
    baseScenario = fc_load_scenario(options.scenario_paths{scenarioIndex});
    for modeIndex = 1:numel(options.anti_swing_modes)
        mode = char(string(options.anti_swing_modes{modeIndex}));
        scenario = baseScenario;
        scenario.controller.anti_swing_mode = mode;
        scenario.meta.name = sprintf('%s_%s', char(string(baseScenario.meta.name)), mode);
        scenario.meta.base_scenario = char(string(baseScenario.meta.name));
        scenario.meta.research_suite_factor = 'anti_swing_mode';
        if isfield(scenario, 'outputs')
            scenario.outputs.export_animation = logical(options.export_animation);
        end
        fc_validate_scenario(scenario);

        scenarioPath = fullfile(scenarioDir, [scenario.meta.name '.json']);
        localWriteJson(scenarioPath, scenario);
        matrixPaths{end + 1, 1} = scenarioPath; %#ok<AGROW>
    end
end

runOptions = options;
runOptions = rmfield(runOptions, intersect(fieldnames(runOptions), {'scenario_paths', 'anti_swing_modes'}));
runOptions = fc_normalize_run_options(runOptions);
runOptions.export_animation = logical(options.export_animation);

batchSummary = fc_run_batch(matrixPaths, outputDir, runOptions);

suite = struct();
suite.output_dir = outputDir;
suite.scenario_count = numel(options.scenario_paths);
suite.anti_swing_modes = options.anti_swing_modes;
suite.generated_scenarios = matrixPaths;
suite.runs = batchSummary.runs;

fid = fopen(fullfile(outputDir, 'research_suite_manifest.json'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s', jsonencode(suite, PrettyPrint=true));
fclose(fid);
end

function localWriteJson(path, payload)
fid = fopen(path, 'w', 'n', 'UTF-8');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, '%s', jsonencode(payload, PrettyPrint=true));
end
