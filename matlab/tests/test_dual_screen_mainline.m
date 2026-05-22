function tests = test_dual_screen_mainline
tests = functiontests(localfunctions);
end

function testDualScreenScenarioLoadsAndValidates(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
diagnostics = fc_validate_scenario(scenario);

verifyEmpty(testCase, diagnostics.warnings);
verifyEqual(testCase, scenario.vehicle.count, 2);
verifyEqual(testCase, string(scenario.payload.shape), "screen_panel");
verifyEqual(testCase, string(scenario.controller.payload_tracking), "passive_cable_metrics_only");
verifyEqual(testCase, string(scenario.controller.payload_attitude_control), "cable_wrench");
verifyEqual(testCase, string(scenario.controller.transport_control), "uav_formation_physics");
verifyEqual(testCase, string(scenario.controller.tension_allocator), "none_for_uav_formation_physics");
verifyFalse(testCase, isfield(scenario.controller, 'anti_swing_mode'));
verifyFalse(testCase, isfield(scenario.controller.gains, 'payload_force_assist_limit_n'));
verifyFalse(testCase, isfield(scenario.controller.gains, 'payload_yaw_assist_kp'));
verifyFalse(testCase, isfield(scenario.controller.gains, 'payload_yaw_assist_kd'));
verifyFalse(testCase, isfield(scenario.controller.gains, 'payload_yaw_assist_moment_limit_nm'));
verifyFalse(testCase, any(startsWith(string(fieldnames(scenario.controller.gains)), "dual_cable_equilibrium")));
verifyEqual(testCase, reshape(scenario.controller.gains.payload_position_kp, 1, []), ...
    [0.0 0.0 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, reshape(scenario.controller.gains.payload_position_kd, 1, []), ...
    [0.0 0.0 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, reshape(scenario.controller.gains.payload_attitude_kp, 1, []), ...
    [0.0 0.0 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, reshape(scenario.controller.gains.payload_attitude_kd, 1, []), ...
    [0.0 0.0 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, reshape(scenario.controller.gains.vehicle_cable_force_feedforward_gain, 1, []), ...
    [0.7 0.7 0.9], 'AbsTol', 1e-12);
verifyTrue(testCase, isfield(scenario.payload, 'flexible'));
verifyFalse(testCase, logical(scenario.payload.flexible.enabled));
verifySize(testCase, scenario.payload.attach_points_body_m, [2 3]);
verifyEqual(testCase, reshape(scenario.payload.size_m, 1, []), [2.4 0.08 1.35], 'AbsTol', 1e-9);
end

function testDualScreenDefaultMissionIncludesCruiseTurnHoverAndLanding(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
waypoints = scenario.reference.waypoints;
plannedReference = fc_plan_reference_timing( ...
    scenario.reference, scenario, scenario.solver.t_end_s - scenario.solver.t_start_s);

verifyGreaterThanOrEqual(testCase, size(waypoints, 1), 6);
verifyEqual(testCase, waypoints(1, :), [0.0 0.0 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, waypoints(2, :), [0.0 0.0 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, waypoints(end, 3), 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, waypoints(4, :), waypoints(5, :), 'AbsTol', 1e-12);
verifyGreaterThan(testCase, norm(waypoints(4, 1:2) - waypoints(3, 1:2)), 1.0);
verifyEqual(testCase, waypoints(4, :), waypoints(5, :), 'AbsTol', 1e-12);
verifyEqual(testCase, waypoints(5, :), waypoints(6, :), 'AbsTol', 1e-12);
verifyGreaterThan(testCase, norm(waypoints(7, 1:2) - waypoints(6, 1:2)), 1.0);
verifyEqual(testCase, waypoints(7, :), waypoints(8, :), 'AbsTol', 1e-12);
verifyGreaterThan(testCase, norm(waypoints(9, 1:2) - waypoints(8, 1:2)), 0.8);
verifyEqual(testCase, waypoints(9, :), waypoints(10, :), 'AbsTol', 1e-12);
verifyGreaterThan(testCase, norm(waypoints(11, 1:2) - waypoints(10, 1:2)), 0.25);
verifyEqual(testCase, waypoints(11, :), waypoints(12, :), 'AbsTol', 1e-12);
verifyGreaterThan(testCase, norm(waypoints(13, 1:2) - waypoints(12, 1:2)), 0.8);
verifyGreaterThan(testCase, plannedReference.total_duration_s, 540.0);
verifyEqual(testCase, reshape(scenario.reference.segment_hold_s, 1, []), ...
    zeros(1, 15), 'AbsTol', 1e-12);
verifyEqual(testCase, reshape(scenario.reference.segment_duration_s, 1, []), ...
    [30.0 15.0 60.0 15.0 105.0 60.0 15.0 65.0 15.0 90.0 15.0 55.0 20.0 50.0 40.0], 'AbsTol', 1e-12);
verifyTrue(testCase, all(ismember(["lift_to_A", "translate_A_to_B_fore_aft", ...
    "spin_left_90_at_B", "translate_B_to_C", "translate_C_to_D", ...
    "arc_D_to_Dprime_left_90", "translate_Dprime_to_A"], string(scenario.reference.segment_labels))));
end

function testDualScreenMainlineUsesSpikeMitigationParameters(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
labels = string(scenario.reference.segment_labels);
durations = reshape(scenario.reference.segment_duration_s, 1, []);

verifyEqual(testCase, durations(labels == "spin_left_90_at_B"), 105.0, 'AbsTol', 1e-12);
verifyEqual(testCase, durations(labels == "translate_C_to_D"), 65.0, 'AbsTol', 1e-12);
verifyEqual(testCase, durations(labels == "arc_D_to_Dprime_left_90"), 90.0, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.reference.corner_blend_fraction, 0.28, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.solver.t_end_s, 655.0, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.solver.max_t_end_s, 800.0, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.cables.stiffness_npm, 2400.0, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.cables.damping_nsm, 220.0, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.cables.engagement_smoothing_m, 0.12, 'AbsTol', 1e-12);
verifyEqual(testCase, reshape(scenario.payload.angular_damping, 1, []), ...
    [25.0 25.0 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.vehicle.actuator_time_constant_s, 0.16, 'AbsTol', 1e-12);
verifyEqual(testCase, reshape(scenario.controller.gains.vehicle_cable_force_feedforward_gain, 1, []), ...
    [0.7 0.7 0.9], 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.controller.gains.vehicle_cable_force_filter_tau_s, 0.45, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.controller.gains.vehicle_cable_force_slew_limit_nps, 450.0, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.controller.gains.payload_attitude_soft_limit_start_ratio, 0.70, 'AbsTol', 1e-12);
end

function testPayloadDynamicsContainsNoHiddenEquilibriumForce(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
source = fileread(fullfile(rootDir, 'matlab', 'fc_simulate_scenario.m'));

verifyFalse(testCase, contains(source, 'localDualCableEquilibriumPayloadDynamics'));
verifyFalse(testCase, contains(source, 'dual_cable_equilibrium'));
verifyTrue(testCase, contains(source, 'payloadForce = sum(coupling.payloadForcesN, 1)'));
verifyTrue(testCase, contains(source, 'payloadAccel = payloadForce ./ scenario.payload.mass_kg + [0 0 -9.81]'));
end

function testDefaultRouteIsApproximatelySquare(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
route = scenario.mission.route.points_m;
pointA = reshape(route.A, 1, []);
pointB = reshape(route.B, 1, []);
pointC = reshape(route.C, 1, []);
pointD = reshape(route.D, 1, []);
pointDPrime = reshape(route.D_prime, 1, []);
side = scenario.mission.route.side_length_m;
radius = scenario.mission.route.corner_radius_m;
turnCenter = reshape(scenario.mission.route.turn_center_m, 1, []);

verifyEqual(testCase, pointA, [0.0 0.0 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, pointB, [side 0.0 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, pointC, [side side 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, pointD, [radius side 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, pointDPrime, [0.0 side - radius 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, norm(pointB(1:2) - pointA(1:2)), side, 'AbsTol', 1e-12);
verifyEqual(testCase, norm(pointC(1:2) - pointB(1:2)), side, 'AbsTol', 1e-12);
verifyEqual(testCase, norm(pointD(1:2) - pointC(1:2)), side - radius, 'AbsTol', 1e-12);
verifyEqual(testCase, norm(pointA(1:2) - pointDPrime(1:2)), side - radius, 'AbsTol', 1e-12);
verifyEqual(testCase, norm(pointD(1:2) - turnCenter(1:2)), radius, 'AbsTol', 1e-12);
verifyEqual(testCase, norm(pointDPrime(1:2) - turnCenter(1:2)), radius, 'AbsTol', 1e-12);
verifyLessThan(testCase, norm(pointA(1:2) - scenario.reference.waypoints(end - 2, 1:2)), 0.08);
end

function testDefaultDualScreenMissionUsesExplicitYawTurnAndSlackLanding(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));

verifyTrue(testCase, isfield(scenario, 'mission'));
verifyTrue(testCase, isfield(scenario.mission, 'landing'));
verifyEqual(testCase, string(scenario.mission.landing.mode), "slack_cable_land_connected");
verifyEqual(testCase, string(scenario.reference.heading_mode), "yaw_waypoints");
verifyTrue(testCase, isfield(scenario.reference, 'yaw_waypoints_rad'));

labels = string(scenario.reference.segment_labels);
yawTurnIndex = find(labels == "spin_left_90_at_B", 1, 'first');
verifyNotEmpty(testCase, yawTurnIndex);
verifyEqual(testCase, scenario.reference.waypoints(yawTurnIndex, :), ...
    scenario.reference.waypoints(yawTurnIndex + 1, :), 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.reference.yaw_waypoints_rad(yawTurnIndex), 0, 'AbsTol', 1e-12);
verifyEqual(testCase, scenario.reference.yaw_waypoints_rad(yawTurnIndex + 1), pi / 2, 'AbsTol', 1e-9);
arcIndex = find(labels == "arc_D_to_Dprime_left_90", 1, 'first');
verifyNotEmpty(testCase, arcIndex);
verifyEqual(testCase, string(scenario.reference.segment_path_types(arcIndex)), "arc_ccw");
verifyEqual(testCase, scenario.reference.yaw_waypoints_rad(arcIndex), pi / 2, 'AbsTol', 1e-9);
verifyEqual(testCase, scenario.reference.yaw_waypoints_rad(arcIndex + 1), pi, 'AbsTol', 1e-9);
route = scenario.mission.route.points_m;
pointA = reshape(route.A, 1, []);
pointB = reshape(route.B, 1, []);
pointC = reshape(route.C, 1, []);
pointD = reshape(route.D, 1, []);
pointDPrime = reshape(route.D_prime, 1, []);
verifyEqual(testCase, pointA, [0.0 0.0 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, norm(pointB(1:2) - pointA(1:2)), scenario.mission.route.side_length_m, 'AbsTol', 1e-12);
verifyEqual(testCase, norm(pointC(1:2) - pointB(1:2)), scenario.mission.route.side_length_m, 'AbsTol', 1e-12);
verifyLessThan(testCase, norm(pointD(1:2) - pointC(1:2)), scenario.mission.route.side_length_m);
verifyLessThan(testCase, norm(pointDPrime(1:2) - pointA(1:2)), scenario.mission.route.side_length_m);
verifyEqual(testCase, string(scenario.mission.route.turn_direction), "ccw");
end

function testArcSegmentReferenceFollowsDToDPrimeLeftTurn(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
plannedReference = fc_plan_reference_timing( ...
    scenario.reference, scenario, scenario.solver.t_end_s - scenario.solver.t_start_s);
labels = string(plannedReference.segment_labels);
arcIndex = find(labels == "arc_D_to_Dprime_left_90", 1, 'first');
arcCenter = plannedReference.segment_arc_centers_m(arcIndex, :);
arcRadius = scenario.mission.route.corner_radius_m;
midArcTime = plannedReference.segment_start_s(arcIndex) + 0.5 * plannedReference.segment_duration_s(arcIndex);
midArc = fc_generate_reference(plannedReference, midArcTime, plannedReference.total_duration_s);

expectedMidPosition = arcCenter + arcRadius .* [cos(3 * pi / 4), sin(3 * pi / 4), 0.0];
radialVector = midArc.position(1:2) - arcCenter(1:2);

verifyEqual(testCase, midArc.position, expectedMidPosition, 'AbsTol', 1e-6);
verifyLessThan(testCase, abs(dot(radialVector, midArc.velocity(1:2))), 1e-9);
verifyLessThan(testCase, midArc.velocity(1), 0);
verifyLessThan(testCase, midArc.velocity(2), 0);
verifyEqual(testCase, midArc.yaw, 3 * pi / 4, 'AbsTol', 1e-6);
end

function testRepeatedWaypointYawTurnKeepsPositionAndRotatesReference(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
referenceCfg = scenario.reference;
referenceCfg.profile = 's_curve_transport';
referenceCfg.heading_mode = 'yaw_waypoints';
referenceCfg.waypoints = [
    0 0 1.2
    1 0 1.2
    1 0 1.2
    1 1 1.2
];
referenceCfg.yaw_waypoints_rad = [0; 0; pi / 2; pi / 2];
referenceCfg.segment_duration_s = [10; 40; 10];
referenceCfg.segment_hold_s = [0; 0; 0];

plannedReference = fc_plan_reference_timing(referenceCfg, scenario, 60);
midTurnTime = plannedReference.segment_start_s(2) + 0.5 * plannedReference.segment_duration_s(2);
midTurn = fc_generate_reference(plannedReference, midTurnTime, plannedReference.total_duration_s);

verifyEqual(testCase, midTurn.position, [1 0 1.2], 'AbsTol', 1e-12);
verifyEqual(testCase, norm(midTurn.velocity), 0, 'AbsTol', 1e-12);
verifyEqual(testCase, midTurn.yaw, pi / 4, 'AbsTol', 1e-6);
end

function testDualScreenUsesTautIndependentCables(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
anchors = scenario.formation.anchors_body_m;
attachPoints = scenario.payload.attach_points_body_m;

verifySize(testCase, anchors, [2 3]);
verifySize(testCase, attachPoints, [2 3]);
verifyFalse(testCase, isfield(scenario.cables, 'junction_body_m'));
nominalLengths = vecnorm(anchors - attachPoints, 2, 2);
verifyGreaterThanOrEqual(testCase, nominalLengths, ones(2, 1) .* scenario.cables.length_m);
verifyLessThan(testCase, max(nominalLengths - scenario.cables.length_m), 0.08);
end

function testValidationRejectsUnsupportedVehicleCounts(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.vehicle.count = 3;

verifyError(testCase, @() fc_validate_scenario(scenario), 'fc_validate_scenario:invalidScenario');
end

function testDurationGuardCatchesIncompleteTerminalRuns(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.solver.max_t_end_s = 1.0;
scenario.solver.stop_condition = 'payload_settled_at_final';

verifyError(testCase, @() fc_simulate_scenario(scenario), 'fc_simulate_scenario:invalidTiming');
end

function testDualScreenTransportIsCableDrivenAndBounded(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.solver.t_end_s = 16.0;
scenario.solver.max_t_end_s = 16.0;
scenario.solver.dt_s = 0.25;
scenario.solver.stop_condition = 'fixed_time';
scenario.reference.waypoints = [0 0 1.2; 0.8 0 1.2];
scenario.reference.max_speed_mps = 0.12;
scenario.reference.max_accel_mps2 = 0.08;
scenario.reference.corner_blend_fraction = 0.01;

result = fc_simulate_scenario(scenario);

verifyFalse(testCase, any(isnan(result.payloadPosition(:))));
verifyEqual(testCase, size(result.uavPosition, 2), 2);
verifyGreaterThan(testCase, result.payloadPosition(end, 1), 0.25);
verifyGreaterThan(testCase, max(vecnorm(result.payloadPosition - result.referencePosition, 2, 2)), 1e-3);
verifyGreaterThan(testCase, max(result.tensions(:)) - min(result.tensions(:)), 1.0);
verifyLessThan(testCase, localMaxCableLengthError(result, scenario), 0.20);
verifyTrue(testCase, isfield(result, 'cableLengthsM'));
verifyLessThan(testCase, result.metrics.max_cable_length_error_m, 0.20);
verifyGreaterThan(testCase, result.metrics.max_cable_length_error_m, 1e-4);
verifyLessThan(testCase, result.metrics.max_payload_attitude_deg, 16.0);
verifyGreaterThanOrEqual(testCase, result.metrics.min_uav_separation_m, scenario.vehicle.dynamics.min_uav_separation_m - 1e-3);
end

function testUavFormationPhysicsSetpointTracksReferenceCenter(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.solver.t_end_s = 10.0;
scenario.solver.max_t_end_s = 10.0;
scenario.solver.dt_s = 0.25;
scenario.solver.stop_condition = 'fixed_time';
scenario.vehicle.dynamics.target_step_scale = 50.0;
scenario.reference.waypoints = [0 0 0; 0 0 1.2];
scenario.reference.yaw_waypoints_rad = [0; 0];
scenario.reference.segment_duration_s = 10.0;
scenario.reference.segment_hold_s = 0.0;
scenario.reference.max_speed_mps = 0.20;
scenario.reference.max_accel_mps2 = 0.08;

result = fc_simulate_scenario(scenario);
expected = localExpectedFormationSetpoints(result, scenario);
setpointError = squeeze(vecnorm(result.uavPositionSetpoint - expected, 2, 3));
transportMask = ~(string(result.missionPhase) == "uav_land" | string(result.missionPhase) == "complete");
payloadBased = zeros(size(expected));
for sampleIndex = 1:numel(result.time)
    payloadBased(sampleIndex, :, :) = result.payloadPosition(sampleIndex, :) + scenario.formation.anchors_body_m;
end
payloadBasedError = squeeze(vecnorm(result.uavPositionSetpoint - payloadBased, 2, 3));

correctionLimit = norm(scenario.controller.gains.formation_center_correction_limit_m);
verifyLessThanOrEqual(testCase, max(setpointError(transportMask, :), [], 'all'), correctionLimit + 0.02);
verifyGreaterThan(testCase, max(payloadBasedError(transportMask, :), [], 'all'), 0.01);
end

function testZeroYawLeadKeepsFormationOnReferenceYaw(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.solver.t_end_s = 8.0;
scenario.solver.max_t_end_s = 8.0;
scenario.solver.dt_s = 0.25;
scenario.solver.stop_condition = 'fixed_time';
scenario.reference.waypoints = [0 0 0; 0 0 0.6];
scenario.reference.yaw_waypoints_rad = [0; 0];
scenario.reference.segment_duration_s = 8.0;
scenario.reference.segment_hold_s = 0.0;
scenario.formation.yaw_lead_limit_rad = 0.0;

result = fc_simulate_scenario(scenario);
expected = localExpectedFormationSetpoints(result, scenario);
expectedY = squeeze(expected(:, :, 2));
actualTargetY = squeeze(result.uavPositionSetpoint(:, :, 2));

verifyLessThan(testCase, max(abs(actualTargetY(:) - expectedY(:))), 1e-9);
end

function testDualScreenTurnYawRespondsWithoutExactPoseReplay(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.solver.t_end_s = 16.0;
scenario.solver.max_t_end_s = 16.0;
scenario.solver.dt_s = 0.25;
scenario.solver.stop_condition = 'fixed_time';
if isfield(scenario, 'mission')
    scenario = rmfield(scenario, 'mission');
end
scenario.reference.waypoints = [0 0 1.2; 0.7 0 1.2; 0.7 0.6 1.2];
scenario.reference.yaw_waypoints_rad = [0; 0; pi / 2];
scenario.reference.heading_mode = 'yaw_waypoints';
scenario.reference.segment_duration_s = [6; 10];
scenario.reference.segment_hold_s = [0; 0];
scenario.reference.max_speed_mps = 0.16;
scenario.reference.max_accel_mps2 = 0.10;
scenario.reference.corner_blend_fraction = 0.01;

result = fc_simulate_scenario(scenario);
payloadYaw = localWrapToPi(result.payloadEulerRad(:, 3));
finalReferenceYaw = pi / 2;

verifyFalse(testCase, any(isnan(result.payloadEulerRad(:))));
verifyGreaterThan(testCase, max(payloadYaw) - min(payloadYaw), 5 * pi / 180);
verifyLessThan(testCase, abs(localWrapToPi(payloadYaw(end) - finalReferenceYaw)), 95 * pi / 180);
verifyGreaterThan(testCase, max(vecnorm(result.payloadPosition - result.referencePosition, 2, 2)), 1e-3);
verifyLessThan(testCase, localMaxCableLengthError(result, scenario), 0.20);
end

function testDefaultDualScreenDemoIsStableLowSpeedShowcase(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.solver.dt_s = 0.25;
scenario.outputs.export_animation = false;

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, logical(result.metrics.terminal_settled));
verifyEqual(testCase, result.metrics.mission_completed, 1);
verifyEqual(testCase, result.metrics.payload_placed, 1);
verifyEqual(testCase, result.metrics.uav_landed, 1);
verifyFalse(testCase, any(isnan(result.payloadPosition(:))));
verifyLessThan(testCase, result.metrics.final_payload_tracking_error_m, 0.25);
verifyEqual(testCase, result.metrics.tension_violation_count, 0);
verifyLessThan(testCase, result.metrics.max_cable_length_error_m, 0.20);
verifyGreaterThan(testCase, result.metrics.max_cable_length_error_m, 1e-4);
verifyGreaterThan(testCase, result.referenceCompleteTimeS, 100.0);
verifyLessThan(testCase, result.metrics.final_altitude_m, 0.03);
verifyLessThan(testCase, result.metrics.max_swing_deg, 8.0);
verifyLessThan(testCase, result.metrics.max_payload_attitude_deg, 5.8);
verifyLessThan(testCase, result.metrics.max_payload_prelimit_attitude_deg, 6.4);
verifyLessThan(testCase, result.metrics.max_tension_n, 270.0);
verifyLessThan(testCase, result.metrics.max_tension_slew_nps, 500.0);
verifyEqual(testCase, result.metrics.retension_event_count, 0);
verifyLessThan(testCase, result.metrics.payload_attitude_limit_active_ratio, 0.75);
verifyLessThan(testCase, localPayloadTiltRateRmsForPhases(result, ...
    ["translate_B_to_C", "hover_C", "translate_C_to_D", "hover_D"]), 0.25);
verifyLessThan(testCase, localPayloadTiltRateRmsForPhases(result, ...
    "arc_D_to_Dprime_left_90"), 1.5);
verifyLessThan(testCase, result.metrics.terminal_swing_deg, 2.0);
verifyLessThan(testCase, result.metrics.max_payload_yaw_rate_rads, 0.25);
verifyLessThan(testCase, abs(result.metrics.final_payload_yaw_error_deg), 8.0);
verifyLessThan(testCase, result.metrics.max_uav_position_setpoint_error_m, 0.80);
verifyLessThan(testCase, result.metrics.max_uav_tilt_deg, 18.0);
verifyLessThan(testCase, result.metrics.uav_cable_feedforward_residual_rms_n, 160.0);
verifyLessThan(testCase, max(squeeze(result.uavPosition(end, :, 3))), 0.08);
verifyLessThan(testCase, max(result.tensions(end, :)), 1e-6);
verifyLessThan(testCase, max(result.tensions(end, :)), 1e-6);
end

function testScreenPanelRendererReturnsGraphics(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

handles = fc_render_payload_screen(ax, [0 0 1.2], [0 0 pi / 4], scenario, struct('ShowLabels', false));

verifyNotEmpty(testCase, handles);
verifyTrue(testCase, all(cellfun(@isgraphics, handles)));
end

function testReferenceMarkersShowWaypointsAndGoal(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

handles = fc_render_reference_markers(ax, scenario);

verifyTrue(testCase, isfield(handles, 'waypoints'));
verifyTrue(testCase, isfield(handles, 'goal'));
verifyTrue(testCase, isgraphics(handles.waypoints));
verifyTrue(testCase, isgraphics(handles.goal));
verifyEqual(testCase, numel(get(handles.waypoints, 'XData')), size(scenario.reference.waypoints, 1));
verifyEqual(testCase, get(handles.goal, 'XData'), scenario.reference.waypoints(end, 1), 'AbsTol', 1e-12);
end

function testPlotResultsExportsChineseAndEnglishSummaries(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
result = localSyntheticTwoVehicleResult(scenario);
outputDir = tempname;
mkdir(outputDir);
cleanup = onCleanup(@() rmdir(outputDir, 's'));

exported = fc_plot_results(result, scenario, outputDir);

verifyTrue(testCase, isfile(fullfile(outputDir, 'summary.png')));
verifyTrue(testCase, isfile(fullfile(outputDir, 'summary_cn.png')));
verifyTrue(testCase, isfile(fullfile(outputDir, 'summary_en.png')));
verifyTrue(testCase, any(strcmp(exported.files, fullfile(outputDir, 'summary_cn.png'))));
verifyTrue(testCase, any(strcmp(exported.files, fullfile(outputDir, 'summary_en.png'))));
verifyEqual(testCase, string(exported.languages), ["cn", "en"]);
end

function testAnimationExportHonorsFrameAndDelayOptions(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.outputs.animation_max_frames = 5;
scenario.outputs.animation_delay_s = 0.10;
result = localSyntheticTwoVehicleResult(scenario);
result.time = (0:0.1:1.1)';
sampleCount = numel(result.time);
result.payloadPosition = [zeros(sampleCount, 1), linspace(0, 0.6, sampleCount)', ones(sampleCount, 1)];
result.desiredPosition = result.payloadPosition;
result.referencePosition = result.desiredPosition;
result.swingAngleRad = zeros(sampleCount, 1);
result.vehicleThrustRatio = ones(sampleCount, scenario.vehicle.count) * 0.3;
result.tensions = ones(sampleCount, scenario.vehicle.count) * 120;
result.payloadEulerRad = zeros(sampleCount, 3);
result.uavPosition = zeros(sampleCount, scenario.vehicle.count, 3);
result.uavEulerRad = zeros(sampleCount, scenario.vehicle.count, 3);
for index = 1:sampleCount
    result.uavPosition(index, :, :) = scenario.formation.anchors_body_m + result.payloadPosition(index, :);
end
outputPath = [tempname, '.gif'];
cleanup = onCleanup(@() localDeleteFile(outputPath));

fc_export_animation(result, scenario, outputPath);
info = imfinfo(outputPath);
expectedDelayCentiseconds = round(scenario.outputs.animation_delay_s * 100);

verifyNumElements(testCase, info, scenario.outputs.animation_max_frames);
verifyEqual(testCase, info(1).DelayTime, expectedDelayCentiseconds, 'AbsTol', 1);
end

function testAnimationExportUsesEnglishOverlayAndIntegerPlaybackSpeed(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json'));
scenario.outputs.animation_max_frames = 6;
scenario.outputs.animation_delay_s = 0.05;
result = localSyntheticTwoVehicleResult(scenario);
result.time = (0:0.2:2.0)';
sampleCount = numel(result.time);
result.payloadPosition = [zeros(sampleCount, 1), linspace(0, 1.0, sampleCount)', ones(sampleCount, 1)];
result.desiredPosition = result.payloadPosition;
result.referencePosition = result.desiredPosition;
result.swingAngleRad = zeros(sampleCount, 1);
result.vehicleThrustRatio = ones(sampleCount, scenario.vehicle.count) * 0.3;
result.tensions = ones(sampleCount, scenario.vehicle.count) * 120;
result.payloadEulerRad = zeros(sampleCount, 3);
result.uavPosition = zeros(sampleCount, scenario.vehicle.count, 3);
result.uavEulerRad = zeros(sampleCount, scenario.vehicle.count, 3);
result.missionPhase = strings(sampleCount, 1);
result.missionPhase(1:ceil(sampleCount / 2)) = "translate_B_to_C";
result.missionPhase(ceil(sampleCount / 2) + 1:end) = "arc_D_to_Dprime_left_90";
for index = 1:sampleCount
    result.uavPosition(index, :, :) = scenario.formation.anchors_body_m + result.payloadPosition(index, :);
end
outputPath = [tempname, '.gif'];
cleanup = onCleanup(@() localDeleteFile(outputPath));

metadata = fc_export_animation(result, scenario, outputPath);

verifyEqual(testCase, metadata.language, "en");
verifyEqual(testCase, metadata.title, "Dual-UAV Rigid Screen Transport");
verifyTrue(testCase, metadata.playback_speed_multiplier == round(metadata.playback_speed_multiplier));
verifyGreaterThanOrEqual(testCase, metadata.playback_speed_multiplier, 1);
verifyFalse(testCase, any(contains(metadata.phase_labels, "_")));
verifyTrue(testCase, any(metadata.phase_labels == "Straight translation from waypoint B to waypoint C"));
verifyTrue(testCase, any(metadata.phase_labels == "Left 90-degree turn from waypoint D to waypoint D prime"));
verifyEqual(testCase, metadata.uav_labels, ["UAV1", "UAV2"]);
verifyEqual(testCase, metadata.payload_label, "Rigid display screen");
verifyEqual(testCase, metadata.scale_bar_label, "1 m");
verifyEqual(testCase, metadata.inset_label, "Top view");
end

function result = localSyntheticTwoVehicleResult(scenario)
time = (0:0.1:0.3)';
n = numel(time);
result = struct();
result.time = time;
result.payloadPosition = [zeros(n, 1), linspace(0, 0.3, n)', ones(n, 1)];
result.desiredPosition = result.payloadPosition;
result.referencePosition = result.desiredPosition;
result.swingAngleRad = zeros(n, 1);
result.vehicleThrustRatio = ones(n, scenario.vehicle.count) * 0.3;
result.tensions = ones(n, scenario.vehicle.count) * 120;
result.formationSpacingM = ones(n, 1) * 2.6;
result.energyProxy = zeros(n, 1);
result.payloadEulerRad = [zeros(n, 2), linspace(0, pi / 2, n)'];
result.payloadBodyRateRadS = zeros(n, 3);
result.uavPosition = zeros(n, scenario.vehicle.count, 3);
result.uavEulerRad = zeros(n, scenario.vehicle.count, 3);
for index = 1:n
    result.uavPosition(index, :, :) = scenario.formation.anchors_body_m + result.payloadPosition(index, :);
end
result.uavSafetyLimited = false(n, scenario.vehicle.count);
result.uavEmergencyHoldActive = false(n, scenario.vehicle.count);
result.uavThrustSaturated = false(n, scenario.vehicle.count);
result.tensionForceResidualN = zeros(n, 1);
result.sceneObstacles = [];
result.recentTrailDurationS = 2.0;
result.referenceCompleteTimeS = time(end);
result.terminalSettled = true;
result.terminalSettleTimeS = time(end);
result.terminalReason = "payload_settled";
result.metrics = fc_evaluate_metrics(result, scenario);
end

function localDeleteFile(pathValue)
if isfile(pathValue)
    delete(pathValue);
end
end

function value = localWrapToPi(value)
value = mod(value + pi, 2 * pi) - pi;
end

function maxError = localMaxCableLengthError(result, scenario)
attachPoints = scenario.payload.attach_points_body_m;
cableLength = scenario.cables.length_m;
maxError = 0.0;
for sampleIndex = 1:numel(result.time)
    payloadPosition = result.payloadPosition(sampleIndex, :);
    payloadEuler = result.payloadEulerRad(sampleIndex, :);
    rotation = localRotationMatrix(payloadEuler);
    for uavIndex = 1:size(result.uavPosition, 2)
        attachWorld = payloadPosition + (rotation * attachPoints(uavIndex, :)')';
        uavPosition = squeeze(result.uavPosition(sampleIndex, uavIndex, :))';
        maxError = max(maxError, abs(norm(uavPosition - attachWorld) - cableLength));
    end
end
end

function rateRms = localPayloadTiltRateRmsForPhases(result, phaseNames)
phases = string(result.missionPhase(:));
phaseNames = string(phaseNames);
mask = ismember(phases, phaseNames);
indices = find(mask);
if numel(indices) < 2
    rateRms = 0.0;
    return;
end
time = result.time(indices);
tiltDeg = rad2deg(vecnorm(result.payloadEulerRad(indices, 1:2), 2, 2));
dt = diff(time);
valid = dt > 0;
rate = diff(tiltDeg);
rate = rate(valid) ./ dt(valid);
if isempty(rate)
    rateRms = 0.0;
    return;
end
rateRms = sqrt(mean(rate .^ 2));
end

function expected = localExpectedFormationSetpoints(result, scenario)
sampleCount = numel(result.time);
uavCount = scenario.vehicle.count;
expected = zeros(sampleCount, uavCount, 3);
for sampleIndex = 1:sampleCount
    offsets = localRotateOffsetsYaw(scenario.formation.anchors_body_m, result.referenceYawRad(sampleIndex));
    for uavIndex = 1:uavCount
        expected(sampleIndex, uavIndex, :) = result.referencePosition(sampleIndex, :) + offsets(uavIndex, :);
    end
end
end

function rotation = localRotationMatrix(euler)
roll = euler(1);
pitch = euler(2);
yaw = euler(3);
cr = cos(roll); sr = sin(roll);
cp = cos(pitch); sp = sin(pitch);
cy = cos(yaw); sy = sin(yaw);
rotation = [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr
    -sp, cp * sr, cp * cr
];
end

function offsets = localRotateOffsetsYaw(offsets, yaw)
cy = cos(yaw);
sy = sin(yaw);
rotation = [
    cy, -sy, 0
    sy, cy, 0
    0, 0, 1
];
offsets = (rotation * offsets')';
end
