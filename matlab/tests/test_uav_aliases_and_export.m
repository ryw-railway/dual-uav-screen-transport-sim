function tests = test_uav_aliases_and_export
tests = functiontests(localfunctions);
end

function testSimulationIncludesUavAliases(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));
scenario.solver.t_end_s = 0.3;
scenario.solver.dt_s = 0.1;

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result, 'vehiclePosition'));
verifyTrue(testCase, isfield(result, 'uavPosition'));
verifyTrue(testCase, isfield(result, 'uavEulerRad'));
verifyTrue(testCase, isfield(result, 'uavBodyRateRadS'));
verifyTrue(testCase, isfield(result, 'uavCommandedThrustN'));
verifyEqual(testCase, result.uavPosition, result.vehiclePosition, 'AbsTol', 1e-12);
verifyEqual(testCase, result.uavEulerRad, result.vehicleEulerRad, 'AbsTol', 1e-12);
end

function testExportIncludesUavAndTrackingColumns(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));
scenario.solver.t_end_s = 0.3;
scenario.solver.dt_s = 0.1;
scenario.outputs.export_animation = false;
outputDir = fullfile(tempdir, ['fc_uav_export_' char(java.util.UUID.randomUUID)]);

result = fc_simulate_scenario(scenario);
fc_export_results(result, scenario, outputDir);
timeseries = readtable(fullfile(outputDir, 'timeseries.csv'));

verifyTrue(testCase, any(strcmp(timeseries.Properties.VariableNames, 'payload_tracking_error_m')));
verifyTrue(testCase, any(strcmp(timeseries.Properties.VariableNames, 'uav1_x_m')));
verifyTrue(testCase, any(strcmp(timeseries.Properties.VariableNames, 'uav4_yaw_rad')));
verifyTrue(testCase, any(strcmp(timeseries.Properties.VariableNames, 'uav3_tension_n')));
end
