function tests = test_scenario_catalog_and_stability_metrics
tests = functiontests(localfunctions);
end

function testScenarioCatalogIsSortedAndAnnotated(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
catalog = fc_scenario_catalog(fullfile(rootDir, 'configs', 'scenarios'));

files = string({catalog.file_name});
verifyEqual(testCase, numel(files), numel(unique(files)));
verifyEqual(testCase, files(1), "dual_screen_rigid_transport.json");
verifyTrue(testCase, catalog(1).recommended);
verifyEqual(testCase, string(catalog(end).status), "legacy");

for idx = 1:numel(catalog)
    scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', catalog(idx).file_name));
    verifyTrue(testCase, isfield(scenario.meta, 'role'));
    verifyTrue(testCase, isfield(scenario.meta, 'status'));
    verifyTrue(testCase, isfield(scenario.meta, 'recommended'));
    verifyTrue(testCase, isfield(scenario.meta, 'display_name'));
end
end

function testFc200StabilityDiagnosticsExist(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
scenario.solver.t_end_s = 0.5;
scenario.solver.max_t_end_s = 0.8;
scenario.solver.dt_s = 0.1;
scenario.solver.stop_condition = 'fixed_time';

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result, 'tensionForceResidualN'));
verifyTrue(testCase, isfield(result, 'payloadAttitudeErrorRad'));
verifyTrue(testCase, isfield(result, 'graphicsRendererInfo'));
verifyTrue(testCase, isfield(result.metrics, 'max_payload_attitude_deg'));
verifyTrue(testCase, isfield(result.metrics, 'final_payload_error_m'));
verifyTrue(testCase, isfield(result.metrics, 'max_lateral_error_m'));
verifyTrue(testCase, isfield(result.metrics, 'tension_residual_rms_n'));
verifyFalse(testCase, any(isnan(result.tensionForceResidualN(:))));
end

function testRendererInfoHelperIsSafe(testCase)
info = fc_graphics_renderer_info();

verifyTrue(testCase, isstruct(info));
verifyTrue(testCase, isfield(info, 'renderer'));
verifyTrue(testCase, isfield(info, 'hardware_accelerated'));
verifyTrue(testCase, isfield(info, 'device'));
end
