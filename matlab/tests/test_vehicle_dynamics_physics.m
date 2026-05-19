function tests = test_vehicle_dynamics_physics
tests = functiontests(localfunctions);
end

function testDesiredAccelerationDoesNotDirectlyDriveTranslation(testCase)
scenario = localScenario();
state = zeros(1, 12);
command = struct();
command.thrust_n = scenario.vehicle.mass_kg * 9.81;
command.torque_nm = [0 0 0];
command.desired_accel_mps2 = [5 0 0];

derivative = fc_vehicle_dynamics(state, command, scenario, [0 0 0]);

verifyEqual(testCase, derivative(4), 0, 'AbsTol', 1e-9);
verifyEqual(testCase, derivative(5), 0, 'AbsTol', 1e-9);
verifyEqual(testCase, derivative(6), 0, 'AbsTol', 1e-9);
end

function testTiltedAttitudeProducesLateralAcceleration(testCase)
scenario = localScenario();
state = zeros(1, 12);
state(8) = 0.2;
command = struct();
command.thrust_n = scenario.vehicle.mass_kg * 9.81;
command.torque_nm = [0 0 0];

derivative = fc_vehicle_dynamics(state, command, scenario, [0 0 0]);

verifyGreaterThan(testCase, derivative(4), 0.5);
verifyLessThan(testCase, abs(derivative(5)), 1e-9);
end

function scenario = localScenario()
scenario = struct();
scenario.vehicle.mass_kg = 42.0;
scenario.vehicle.inertia_kgm2 = [8 8 13.5];
scenario.vehicle.drag_coeff_linear = 0.0;
scenario.vehicle.max_body_torque_nm = [180 180 95];
scenario.vehicle.dynamics.attitude_damping = 0.12;
end
