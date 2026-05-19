function tests = test_vehicle_6dof
tests = functiontests(localfunctions);
end

function testVehicleControllerProducesBoundedCommand(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));
vehicleState = struct();
vehicleState.position = [0 0 0];
vehicleState.velocity = [0 0 0];
vehicleState.euler = [0 0 0];
vehicleState.bodyRate = [0 0 0];
target = struct('position', [0 0 1.5], 'velocity', [0 0 0], 'yaw', 0);

command = fc_vehicle_controller(vehicleState, target, scenario, 1);

verifyGreaterThan(testCase, command.thrust_n, 0);
verifyLessThanOrEqual(testCase, command.thrust_n, scenario.vehicle.max_total_thrust_n);
verifySize(testCase, command.torque_nm, [1 3]);
verifyLessThanOrEqual(testCase, abs(command.torque_nm), reshape(scenario.vehicle.max_body_torque_nm, 1, []));
verifySize(testCase, command.desired_euler_rad, [1 3]);
end

function testSimulationIncludesFourVehicleStates(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));
scenario.solver.t_end_s = 1.0;
scenario.solver.dt_s = 0.1;

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result, 'vehiclePosition'));
verifyTrue(testCase, isfield(result, 'vehicleEulerRad'));
verifyTrue(testCase, isfield(result, 'vehicleBodyRateRadS'));
verifyTrue(testCase, isfield(result, 'vehicleCommandedThrustN'));
verifyTrue(testCase, isfield(result, 'vehicleCommandedTorqueNm'));
verifyEqual(testCase, size(result.vehiclePosition, 2), 4);
verifyEqual(testCase, size(result.vehiclePosition, 3), 3);
verifyEqual(testCase, size(result.vehicleEulerRad, 2), 4);
verifyFalse(testCase, any(isnan(result.vehicleEulerRad(:))));
verifyLessThan(testCase, max(abs(result.vehicleEulerRad(:))), pi / 3);
verifyTrue(testCase, isfield(result.metrics, 'max_vehicle_attitude_error_deg'));
end
