function tests = test_actuator_lag
tests = functiontests(localfunctions);
end

function testApplyActuatorLagIsFirstOrderAndBounded(testCase)
previous = struct('thrust_n', 0.0, 'torque_nm', [0 0 0]);
command = struct('thrust_n', 100.0, 'torque_nm', [10 -20 30]);

actual = fc_apply_actuator_lag(previous, command, 0.05, 0.1);

verifyEqual(testCase, actual.thrust_n, 50.0, 'AbsTol', 1e-12);
verifyEqual(testCase, actual.torque_nm, [5 -10 15], 'AbsTol', 1e-12);
end

function testSimulationRecordsActualActuatorCommands(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));
scenario.solver.t_end_s = 0.4;
scenario.solver.dt_s = 0.1;

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result, 'uavActualThrustN'));
verifyTrue(testCase, isfield(result, 'uavActualTorqueNm'));
verifyEqual(testCase, size(result.uavActualThrustN), size(result.uavCommandedThrustN));
verifyEqual(testCase, size(result.uavActualTorqueNm), size(result.uavCommandedTorqueNm));
verifyLessThanOrEqual(testCase, max(result.uavActualThrustN(:)), scenario.vehicle.max_total_thrust_n + 1e-9);
verifyTrue(testCase, isfield(result.metrics, 'uav_thrust_command_rate_nps'));
end
