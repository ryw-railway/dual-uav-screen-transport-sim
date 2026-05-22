function tests = test_px4_pid_controller
tests = functiontests(localfunctions);
end

function testPx4PidHoverIsSelfStabilizing(testCase)
scenario = localScenario();
vehicleState = localVehicleState([0 0 2], [0 0 0], [0 0 0], [0 0 0]);
target = localTarget([0 0 2], [0 0 0]);

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyEqual(testCase, command.controller_mode, 'px4_pid_like');
verifyEqual(testCase, command.desired_euler_rad, [0 0 0], 'AbsTol', 1e-9);
verifyEqual(testCase, command.thrust_n, scenario.vehicle.mass_kg * 9.81, 'AbsTol', 1e-6);
verifyFalse(testCase, command.thrust_saturated);
verifyEqual(testCase, command.controller_integral, [0 0 0], 'AbsTol', 1e-9);
end

function testVelocityErrorProducesTiltTarget(testCase)
scenario = localScenario();
vehicleState = localVehicleState([0 0 2], [0 0 0], [0 0 0], [0 0 0]);
target = localTarget([0 0 2], [2 0 0]);

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyGreaterThan(testCase, command.desired_euler_rad(2), 0);
verifyLessThanOrEqual(testCase, abs(command.desired_euler_rad(2)), scenario.vehicle.dynamics.max_tilt_rad);
verifyEqual(testCase, command.desired_euler_rad(1), 0, 'AbsTol', 1e-9);
end

function testTiltTargetAccountsForYawSetpoint(testCase)
scenario = localScenario();
vehicleState = localVehicleState([0 0 2], [0 0 0], [0 0 pi / 2], [0 0 0]);
target = localTarget([0 0 2], [2 0 0]);
target.yaw = pi / 2;

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyGreaterThan(testCase, command.desired_euler_rad(1), 0);
verifyEqual(testCase, command.desired_euler_rad(2), 0, 'AbsTol', 1e-9);
verifyEqual(testCase, command.desired_euler_rad(3), pi / 2, 'AbsTol', 1e-9);
end

function testCableForceVectorFeedforwardCompensatesDisturbance(testCase)
scenario = localScenario();
vehicleState = localVehicleState([0 0 2], [0 0 0], [0 0 0], [0 0 0]);
target = localTarget([0 0 2], [0 0 0]);
cableForce = [120 0 -180];

command = fc_vehicle_controller(vehicleState, target, scenario, 1, cableForce);

verifyEqual(testCase, command.cable_force_feedforward_n, cableForce, 'AbsTol', 1e-9);
verifyLessThan(testCase, command.desired_euler_rad(2), 0);
verifyEqual(testCase, command.desired_euler_rad(1), 0, 'AbsTol', 1e-9);
verifyEqual(testCase, command.thrust_n, scenario.vehicle.mass_kg * 9.81 - cableForce(3), 'AbsTol', 1e-6);
end

function testBodyRateErrorProducesDampingTorque(testCase)
scenario = localScenario();
vehicleState = localVehicleState([0 0 2], [0 0 0], [0 0 0], [0.5 -0.25 0.1]);
target = localTarget([0 0 2], [0 0 0]);

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyLessThan(testCase, command.rate_error_rad_s(1), 0);
verifyGreaterThan(testCase, command.rate_error_rad_s(2), 0);
verifyLessThan(testCase, command.torque_nm(1), 0);
verifyGreaterThan(testCase, command.torque_nm(2), 0);
end

function testIntegralAntiWindupWhenThrustSaturates(testCase)
scenario = localScenario();
scenario.vehicle.max_total_thrust_n = scenario.vehicle.mass_kg * 9.81 * 1.02;
vehicleState = localVehicleState([0 0 0], [0 0 0], [0 0 0], [0 0 0]);
target = localTarget([0 0 20], [0 0 0]);
target.controller_integral = [0 0 100];

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyTrue(testCase, command.thrust_saturated);
verifyLessThanOrEqual(testCase, abs(command.controller_integral), scenario.controller.gains.vehicle_integral_limit);
end

function testSimulationExportsPx4Diagnostics(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
scenario.solver.t_end_s = 0.2;
scenario.solver.max_t_end_s = 0.2;
scenario.solver.dt_s = 0.1;
scenario.solver.stop_condition = 'fixed_time';

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result, 'uavDesiredEulerRad'));
verifyTrue(testCase, isfield(result, 'uavRateErrorRadS'));
verifyTrue(testCase, isfield(result, 'uavControllerIntegral'));
verifyTrue(testCase, isfield(result, 'uavThrustSaturated'));
verifySize(testCase, result.uavDesiredEulerRad, [numel(result.time), 4, 3]);
verifySize(testCase, result.uavThrustSaturated, [numel(result.time), 4]);
end

function scenario = localScenario()
scenario = struct();
scenario.vehicle = struct();
scenario.vehicle.mass_kg = 98.8;
scenario.vehicle.max_total_thrust_n = 4700;
scenario.vehicle.max_body_torque_nm = [520 520 250];
scenario.vehicle.dynamics = struct( ...
    'max_tilt_rad', 0.46, ...
    'max_body_rate_rads', [2.0 2.0 1.4], ...
    'attitude_damping', 0.18);
scenario.controller = struct();
scenario.controller.vehicle_tracking = 'px4_pid_like';
scenario.controller.gains = struct( ...
    'vehicle_position_kp', [0.7 0.7 0.9], ...
    'vehicle_position_kd', [1.6 1.6 2.0], ...
    'vehicle_velocity_kp', [2.8 2.8 3.2], ...
    'vehicle_velocity_ki', [0.35 0.35 0.55], ...
    'vehicle_attitude_kp', [7.0 7.0 3.5], ...
    'vehicle_rate_kd', [2.5 2.5 1.1], ...
    'vehicle_integral_limit', [1.5 1.5 1.0]);
end

function vehicleState = localVehicleState(position, velocity, euler, bodyRate)
vehicleState = struct();
vehicleState.position = position;
vehicleState.velocity = velocity;
vehicleState.euler = euler;
vehicleState.bodyRate = bodyRate;
end

function target = localTarget(position, velocity)
target = struct();
target.position = position;
target.velocity = velocity;
target.yaw = 0.0;
target.dt_s = 0.02;
target.controller_integral = [0 0 0];
end
