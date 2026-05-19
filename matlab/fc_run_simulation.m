function result = fc_run_simulation(configPath, outputDir, options)
%FC_RUN_SIMULATION Run one cooperative transport scenario from JSON config.

if nargin < 2
    outputDir = '';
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

try
    switch options.solver_mode
        case 'matlab_local'
            result = fc_simulate_scenario(scenario);
        case 'python_mirror'
            result = fc_run_python_mirror(configPath, outputDir, options);
        case 'compare'
            comparison = fc_compare_solvers(configPath, outputDir, options);
            result = comparison.matlab_result;
            result.comparison = rmfield(comparison, {'matlab_result', 'python_result'});
    end
catch err
    if options.strict
        rethrow(err);
    end
    warning('fc_run_simulation:fallback', ...
        'Solver mode "%s" failed (%s). Falling back to matlab_local.', options.solver_mode, err.message);
    result = fc_simulate_scenario(scenario);
    options.solver_mode = 'matlab_local';
end

result.metrics = fc_complete_metrics(result.metrics, result, scenario);
result.run = localRunMetadata(scenario, configPath, outputDir, options);

if options.export_results && ~isempty(outputDir) && ~strcmp(options.solver_mode, 'python_mirror')
    fc_export_results(result, scenario, outputDir);
end
end

function run = localRunMetadata(scenario, configPath, outputDir, options)
run = struct();
run.scenario = scenario.meta.name;
run.preset = scenario.vehicle.preset;
run.config_path = configPath;
run.output_dir = outputDir;
run.solver_mode = options.solver_mode;
if isfield(scenario.solver, 'integrator')
    run.integrator = char(string(scenario.solver.integrator));
else
    run.integrator = 'euler';
end
run.strict = options.strict;
end
