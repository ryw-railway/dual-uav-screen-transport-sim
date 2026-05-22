function tests = test_self_stabilized_control
tests = functiontests(localfunctions);
end

function testSelfStabilizeDefaultsToEnabled(testCase)
scenario = localScenario();
scenario.controller = rmfield(scenario.controller, 'self_stabilize_enabled');

verifyTrue(testCase, fc_controller_self_stabilize_enabled(scenario));
end

function testFarWaypointIsLimitedBeforeAttitudeCommand(testCase)
scenario = localScenario();
vehicleState = localVehicleState([0 0 2], [0 0 0], [0 0 0], [0 0 0]);
target = localTarget([100 0 12], [0 0 0], 'load_transport');

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyEqual(testCase, command.control_mode, 'load_transport');
verifyTrue(testCase, command.self_stabilize_active);
verifyTrue(testCase, command.safety_limited);
verifyLessThanOrEqual(testCase, norm(command.velocity_setpoint), scenario.vehicle.dynamics.max_velocity_mps + 1e-9);
verifyLessThanOrEqual(testCase, norm(command.desired_accel_mps2), scenario.vehicle.dynamics.max_accel_mps2 + 1e-9);
verifyLessThanOrEqual(testCase, max(abs(command.attitude_setpoint_rad(1:2))), scenario.vehicle.dynamics.max_tilt_rad + 1e-9);
end

function testEmergencyHoldSuspendsAggressiveTask(testCase)
scenario = localScenario();
vehicleState = localVehicleState([0 0 2], [1 0 0], [0.9 0 0], [3.0 0 0]);
target = localTarget([30 0 12], [0 0 0], 'load_transport');

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyEqual(testCase, command.control_mode, 'emergency_hold');
verifyTrue(testCase, command.emergency_hold_active);
verifyTrue(testCase, command.self_stabilize_active);
verifyLessThan(testCase, abs(command.attitude_setpoint_rad(1)), 1e-9);
verifyLessThanOrEqual(testCase, norm(command.velocity_setpoint), 1e-9);
verifyLessThan(testCase, command.torque_nm(1), 0);
end

function testSafetyConflictLimitsTaskSetpoint(testCase)
scenario = localScenario();
vehicleState = localVehicleState([0 0 2], [0 0 0], [0 0 0], [0 0 0]);
target = localTarget([2 0 2], [0 0 0], 'load_transport');
target.safety_context = struct( ...
    'min_uav_distance_m', 0.6, ...
    'min_payload_clearance_m', 0.5, ...
    'force_emergency', false);

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyTrue(testCase, command.safety_limited);
verifyFalse(testCase, command.emergency_hold_active);
verifyEqual(testCase, command.control_mode, 'load_transport');
end

function testCableFeedforwardFilteringHonorsTauAndSlewLimit(testCase)
scenario = localScenario();
scenario.controller.gains.vehicle_cable_force_feedforward_gain = [1.0 1.0 1.0];
scenario.controller.gains.vehicle_cable_force_filter_tau_s = 0.4;
scenario.controller.gains.vehicle_cable_force_slew_limit_nps = 100.0;
vehicleState = localVehicleState([0 0 2], [0 0 0], [0 0 0], [0 0 0]);
target = localTarget([0 0 2], [0 0 0], 'load_transport');
target.dt_s = 0.1;
target.cable_force_feedforward_prev_n = [0 0 0];

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 200.0);

verifyEqual(testCase, command.cable_force_feedforward_n, [0 0 -10], 'AbsTol', 1e-12);
verifyLessThan(testCase, abs(command.cable_force_feedforward_n(3)), 200.0);
end

function testSimulationExportsSelfStabilizedDiagnostics(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
scenario.solver.t_end_s = 0.2;
scenario.solver.max_t_end_s = 0.2;
scenario.solver.dt_s = 0.1;
scenario.solver.stop_condition = 'fixed_time';

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result, 'uavControlMode'));
verifyTrue(testCase, isfield(result, 'uavSelfStabilizeActive'));
verifyTrue(testCase, isfield(result, 'uavPositionSetpoint'));
verifyTrue(testCase, isfield(result, 'uavVelocitySetpoint'));
verifyTrue(testCase, isfield(result, 'uavAttitudeSetpoint'));
verifyTrue(testCase, isfield(result, 'uavRateSetpoint'));
verifyTrue(testCase, isfield(result, 'uavSafetyLimited'));
verifyTrue(testCase, isfield(result, 'uavEmergencyHoldActive'));
verifySize(testCase, result.uavPositionSetpoint, [numel(result.time), 4, 3]);
verifySize(testCase, result.uavControlMode, [numel(result.time), 4]);
verifyTrue(testCase, any(result.uavSelfStabilizeActive(:)));
end

function testFc200ScenarioUsesSelfStabilizedLoadTransport(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));

verifyTrue(testCase, fc_controller_self_stabilize_enabled(scenario));
verifyEqual(testCase, char(string(scenario.controller.vehicle_tracking)), 'px4_self_stabilized_load_transport');
verifyLessThanOrEqual(testCase, scenario.payload.mass_kg, 200);
verifyTrue(testCase, isfield(scenario.vehicle.dynamics, 'max_velocity_mps'));
verifyTrue(testCase, isfield(scenario.vehicle.dynamics, 'max_accel_mps2'));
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
    'max_velocity_mps', 4.0, ...
    'max_accel_mps2', 2.5, ...
    'min_uav_separation_m', 2.2, ...
    'min_payload_clearance_m', 1.0);
scenario.controller = struct();
scenario.controller.self_stabilize_enabled = true;
scenario.controller.vehicle_tracking = 'px4_self_stabilized_load_transport';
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

function target = localTarget(position, velocity, mode)
target = struct();
target.position_sp = position;
target.velocity_sp = velocity;
target.position = position;
target.velocity = velocity;
target.control_mode = mode;
target.yaw_sp = 0.0;
target.yaw = 0.0;
target.dt_s = 0.02;
target.controller_integral = [0 0 0];
end
