function tests = test_mass_inertia_reference_and_terminal_stop
tests = functiontests(localfunctions);
end

function testMassInertiaPlanningSlowsHeavyPayload(testCase)
scenario = localFc200Scenario();
lightScenario = scenario;
lightScenario.payload.mass_kg = 20.0;

heavyPlan = fc_plan_reference_timing(scenario.reference, scenario, localNominalDuration(scenario));
lightPlan = fc_plan_reference_timing(lightScenario.reference, lightScenario, localNominalDuration(lightScenario));

verifyGreaterThan(testCase, heavyPlan.total_duration_s, lightPlan.total_duration_s);
verifyLessThan(testCase, heavyPlan.effective_max_speed_mps, lightPlan.effective_max_speed_mps);
verifyGreaterThan(testCase, numel(heavyPlan.segment_end_s), 1);
end

function testReferenceAccelerationAndTurnSpeedAreFinite(testCase)
scenario = localFc200Scenario();
plannedReference = fc_plan_reference_timing(scenario.reference, scenario, localNominalDuration(scenario));

straightTime = mean([plannedReference.segment_start_s(2), plannedReference.segment_end_s(2)]);
turnTime = plannedReference.segment_end_s(2) - 0.05;
straightRef = fc_generate_reference(plannedReference, straightTime, plannedReference.total_duration_s);
turnRef = fc_generate_reference(plannedReference, turnTime, plannedReference.total_duration_s);
completeRef = fc_generate_reference(plannedReference, plannedReference.total_duration_s + 0.5, plannedReference.total_duration_s);

verifyTrue(testCase, isfield(straightRef, 'acceleration'));
verifyTrue(testCase, isfield(straightRef, 'jerk_limited_speed_mps'));
verifyTrue(testCase, isfield(straightRef, 'segment_index'));
verifyTrue(testCase, isfield(straightRef, 'is_complete'));
verifyFalse(testCase, any(isnan(straightRef.acceleration)));
verifyFalse(testCase, any(isinf(straightRef.acceleration)));
verifyLessThan(testCase, norm(turnRef.velocity), norm(straightRef.velocity));
verifyTrue(testCase, completeRef.is_complete);
verifyLessThan(testCase, norm(completeRef.velocity), 1e-9);
end

function testPayloadSettledStopExtendsBeyondNominalEnd(testCase)
scenario = localFc200Scenario();
scenario.solver.t_end_s = 0.4;
scenario.solver.max_t_end_s = 7.0;
scenario.solver.dt_s = 0.1;
scenario.solver.stop_condition = 'payload_settled_at_final';
scenario.solver.terminal_position_tolerance_m = 1e-6;
scenario.solver.terminal_speed_tolerance_mps = 1e-6;
scenario.solver.terminal_attitude_tolerance_rad = 1e-6;
scenario.solver.terminal_hold_s = 0.2;
scenario.reference.waypoints = [0 0 0; 0 0 0.4];

result = fc_simulate_scenario(scenario);

verifyGreaterThan(testCase, result.time(end), scenario.solver.t_end_s);
verifyLessThanOrEqual(testCase, result.time(end), scenario.solver.max_t_end_s + 1e-9);
verifyTrue(testCase, isfield(result, 'referenceCompleteTimeS'));
verifyTrue(testCase, isfield(result, 'terminalSettled'));
verifyTrue(testCase, isfield(result, 'terminalSettleTimeS'));
verifyTrue(testCase, isfield(result, 'terminalReason'));
verifyFalse(testCase, result.terminalSettled);
verifyEqual(testCase, char(result.terminalReason), 'max_time_reached');
end

function scenario = localFc200Scenario()
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
scenario.reference.planning_mode = 'mass_inertia_conservative';
scenario.reference.payload_mass_speed_scale_enabled = true;
scenario.reference.max_jerk_mps3 = 0.45;
scenario.reference.turn_speed_scale = 0.55;
end

function duration = localNominalDuration(scenario)
duration = scenario.solver.t_end_s - scenario.solver.t_start_s;
end
