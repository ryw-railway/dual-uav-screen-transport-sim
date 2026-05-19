function tests = test_metrics
tests = functiontests(localfunctions);
end

function testMetricsIncludeResearchFieldsAndPostGustRecovery(testCase)
result = struct();
result.time = (0:5)';
result.payloadPosition = [0 0 0; 0 0 1; 0 0 1.5; 0 0 1.6; 0 0 1.7; 0 0 1.8];
result.referencePosition = [0 0 0; 0 0 1; 0 0 1.5; 0 0 1.8; 0 0 1.8; 0 0 1.8];
result.swingAngleRad = [1 5 10 8 2 1]' * pi / 180;
result.tensions = repmat([100 110 90 100], 6, 1);
result.vehicleThrustRatio = [
    0.5 0.5 0.5 0.5
    0.8 0.8 0.8 0.8
    1.0 0.9 0.9 0.9
    1.1 0.8 0.8 0.8
    0.7 0.7 0.7 0.7
    0.6 0.6 0.6 0.6
];
result.formationSpacingM = [3 3 2.8 2.9 3.1 3.2]';
result.energyProxy = ones(6, 1);

scenario = struct();
scenario.cables = struct('min_tension_n', 80.0, 'max_tension_n', 120.0);
scenario.disturbance.gust_schedule = struct('t_start_s', 1.0, 't_end_s', 2.0, 'vector_mps', [2 0 0]);
scenario.solver.dt_s = 1.0;

metrics = fc_evaluate_metrics(result, scenario);

verifyTrue(testCase, isfield(metrics, 'final_payload_tracking_error_m'));
verifyTrue(testCase, isfield(metrics, 'peak_vehicle_thrust_ratio'));
verifyTrue(testCase, isfield(metrics, 'mean_vehicle_thrust_ratio'));
verifyTrue(testCase, isfield(metrics, 'vehicle_saturation_duration_s'));
verifyTrue(testCase, isfield(metrics, 'min_tension_n'));
verifyTrue(testCase, isfield(metrics, 'max_tension_n'));
verifyTrue(testCase, isfield(metrics, 'tension_violation_count'));
verifyTrue(testCase, isfield(metrics, 'settling_time_s'));
verifyEqual(testCase, metrics.disturbance_recovery_time_s, 4.0, 'AbsTol', 1e-12);
verifyEqual(testCase, metrics.tension_violation_count, 0);
verifyEqual(testCase, metrics.vehicle_saturation_duration_s, 2.0, 'AbsTol', 1e-12);
end
