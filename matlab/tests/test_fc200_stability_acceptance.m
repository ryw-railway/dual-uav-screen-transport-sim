function tests = test_fc200_stability_acceptance
tests = functiontests(localfunctions);
end

function testFc200ShortSmokeRemainsFiniteAndSafe(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json');
scenario = fc_load_scenario(scenarioPath);
scenario.solver.t_end_s = 2.0;
scenario.solver.max_t_end_s = 2.0;
scenario.solver.dt_s = 0.1;
scenario.solver.stop_condition = 'fixed_time';

fprintf('SCENE=%s\n', scenario.meta.name);
result = fc_simulate_scenario(scenario);

verifyEqual(testCase, string(scenario.meta.name), "fc200_box_lift_100kg");
verifyFalse(testCase, any(isnan(result.payloadPosition(:))));
verifyFalse(testCase, any(isnan(result.uavPosition(:))));
verifyGreaterThan(testCase, result.metrics.min_uav_separation_m, 0);
verifyGreaterThan(testCase, result.metrics.min_uav_payload_clearance_m, 0);
verifyLessThanOrEqual(testCase, result.metrics.max_payload_attitude_deg, 35);
verifyEqual(testCase, result.metrics.uav_thrust_saturation_ratio, 0);
end

function testWrappedPayloadAttitudeMetricIgnoresFullTurns(testCase)
result = struct();
result.payloadPosition = [0 0 0; 0 0 0];
result.referencePosition = [0 0 0; 0 0 0];
result.swingAngleRad = [0; 0];
result.tensions = ones(2, 4) * 100;
result.vehicleThrustRatio = zeros(2, 4);
result.energyProxy = zeros(2, 1);
result.formationSpacingM = ones(2, 1);
result.time = [0; 0.1];
result.payloadEulerRad = [2 * pi + 0.1, -2 * pi - 0.2, 0; 0.2, 0.1, 0];
result.uavPosition = zeros(2, 4, 3);
result.uavSafetyLimited = false(2, 4);
result.uavEmergencyHoldActive = false(2, 4);
result.uavThrustSaturated = false(2, 4);
result.tensionForceResidualN = zeros(2, 1);

scenario = localMinimalScenario();
metrics = fc_evaluate_metrics(result, scenario);

verifyLessThan(testCase, metrics.max_payload_attitude_deg, 20);
end

function scenario = localMinimalScenario()
scenario = struct();
scenario.cables = struct('min_tension_n', 10, 'max_tension_n', 500);
scenario.disturbance = struct('gust_schedule', []);
end
