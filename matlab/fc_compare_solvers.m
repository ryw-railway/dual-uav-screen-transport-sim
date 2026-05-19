function comparison = fc_compare_solvers(configPath, outputDir, options)
%FC_COMPARE_SOLVERS Run MATLAB and Python solvers and compare shared metrics.

if nargin < 2 || isempty(outputDir)
    rootDir = fileparts(fileparts(mfilename('fullpath')));
    outputDir = fullfile(rootDir, 'outputs', 'solver_comparison');
end
if nargin < 3
    options = struct();
end
options = fc_normalize_run_options(options);

scenario = fc_load_scenario(configPath);
fc_validate_scenario(scenario);
if ~isempty(options.export_animation)
    scenario.outputs.export_animation = logical(options.export_animation);
end

matlabDir = fullfile(outputDir, 'matlab_local');
pythonDir = fullfile(outputDir, 'python_mirror');
if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

matlabResult = fc_simulate_scenario(scenario);
fc_export_results(matlabResult, scenario, matlabDir);

pythonResult = fc_run_python_mirror(configPath, pythonDir, options);

comparison = struct();
comparison.scenario = scenario.meta.name;
comparison.config_path = configPath;
comparison.output_dir = outputDir;
comparison.matlab_result = matlabResult;
comparison.python_result = pythonResult;
comparison.metric_delta = localMetricDelta(matlabResult.metrics, pythonResult.metrics);

fid = fopen(fullfile(outputDir, 'solver_comparison.json'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s', jsonencode(rmfield(comparison, {'matlab_result', 'python_result'}), PrettyPrint=true));
fclose(fid);
end

function delta = localMetricDelta(matlabMetrics, pythonMetrics)
delta = struct();
matlabFields = fieldnames(matlabMetrics);
pythonFields = fieldnames(pythonMetrics);
commonFields = intersect(matlabFields, pythonFields);
for index = 1:numel(commonFields)
    fieldName = commonFields{index};
    matlabValue = matlabMetrics.(fieldName);
    pythonValue = pythonMetrics.(fieldName);
    if isnumeric(matlabValue) && isnumeric(pythonValue) && isscalar(matlabValue) && isscalar(pythonValue)
        delta.(fieldName) = matlabValue - pythonValue;
    end
end
end
