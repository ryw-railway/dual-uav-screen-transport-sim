function tests = test_app_compatibility
tests = functiontests(localfunctions);
end

function testCompleteMetricsFillsLegacyFields(testCase)
result = localLegacyResult();
scenario = localScenario();

metrics = fc_complete_metrics(result.metrics, result, scenario);

verifyTrue(testCase, isfield(metrics, 'peak_vehicle_thrust_ratio'));
verifyTrue(testCase, isfield(metrics, 'mean_vehicle_thrust_ratio'));
verifyTrue(testCase, isfield(metrics, 'vehicle_saturation_duration_s'));
verifyTrue(testCase, isfield(metrics, 'final_payload_tracking_error_m'));
verifyTrue(testCase, isfield(metrics, 'tension_violation_count'));
verifyEqual(testCase, metrics.peak_vehicle_thrust_ratio, 1.1, 'AbsTol', 1e-12);
verifyEqual(testCase, metrics.tension_violation_count, 0);
end

function testCompleteMetricsDoesNotOverwriteExistingFields(testCase)
result = localLegacyResult();
scenario = localScenario();
result.metrics.peak_vehicle_thrust_ratio = 9.9;

metrics = fc_complete_metrics(result.metrics, result, scenario);

verifyEqual(testCase, metrics.peak_vehicle_thrust_ratio, 9.9, 'AbsTol', 1e-12);
end

function testFormatRunLogLinesToleratesMissingPeakMetric(testCase)
result = localLegacyResult();
scenario = localScenario();

lines = fc_format_run_log_lines(result, scenario, 'outputs\matlab_run', 'python_mirror');

verifyTrue(testCase, any(contains(lines, 'solver_mode: python_mirror')));
verifyTrue(testCase, any(contains(lines, 'peak_vehicle_thrust_ratio: 1.1000')));
end

function result = localLegacyResult()
result = struct();
result.time = (0:2)';
result.payloadPosition = [0 0 0; 0 0 1; 0 0 1.5];
result.referencePosition = [0 0 0; 0 0 1.1; 0 0 1.6];
result.swingAngleRad = [0.1; 0.05; 0.02];
result.vehicleThrustRatio = [
    0.5 0.6 0.7 0.8
    0.9 1.1 0.8 0.7
    0.6 0.6 0.6 0.6
];
result.tensions = [
    100 100 100 100
    110 100 90 100
    100 100 100 100
];
result.formationSpacingM = [3; 3; 3];
result.energyProxy = [1; 1; 1];
result.metrics = struct();
result.metrics.rms_payload_tracking_error_m = 0.1;
result.metrics.max_swing_deg = 5.0;
result.metrics.tension_balance_index = 0.95;
end

function scenario = localScenario()
scenario = struct();
scenario.meta.name = 'legacy_result';
scenario.solver.integrator = 'rk4';
scenario.solver.dt_s = 1.0;
scenario.cables.min_tension_n = 80.0;
scenario.cables.max_tension_n = 120.0;
scenario.disturbance.gust_schedule = [];
end
