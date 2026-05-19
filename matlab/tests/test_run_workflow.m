function tests = test_run_workflow
tests = functiontests(localfunctions);
end

function testRunSimulationAcceptsOptions(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json');
options = struct('solver_mode', 'matlab_local', 'export_results', false, 'export_animation', false);

result = fc_run_simulation(scenarioPath, '', options);

verifyGreaterThan(testCase, result.metrics.final_altitude_m, 1.0);
verifyEqual(testCase, result.run.solver_mode, 'matlab_local');
verifyEqual(testCase, result.run.integrator, 'rk4');
end

function testRunBatchWritesAggregateOutputs(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json');
outputDir = fullfile(tempdir, ['fc_batch_test_' char(java.util.UUID.randomUUID)]);
options = struct('solver_mode', 'matlab_local', 'export_animation', false);

summary = fc_run_batch({scenarioPath}, outputDir, options);

verifyEqual(testCase, numel(summary.runs), 1);
verifyTrue(testCase, isfile(fullfile(outputDir, 'batch_summary.csv')));
verifyTrue(testCase, isfile(fullfile(outputDir, 'batch_manifest.json')));
verifyTrue(testCase, isfile(fullfile(outputDir, 'figures', 'comparison_metrics.png')));
end

function testResearchSuiteCanRunSmallMatrix(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json');
outputDir = fullfile(tempdir, ['fc_suite_test_' char(java.util.UUID.randomUUID)]);
options = struct();
options.scenario_paths = {scenarioPath};
options.anti_swing_modes = {'none', 'lqr'};
options.export_animation = false;

suite = fc_run_research_suite(outputDir, options);

verifyEqual(testCase, numel(suite.runs), 2);
verifyTrue(testCase, isfile(fullfile(outputDir, 'batch_summary.csv')));
verifyTrue(testCase, isfile(fullfile(outputDir, 'research_suite_manifest.json')));
end
