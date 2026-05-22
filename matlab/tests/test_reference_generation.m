function tests = test_reference_generation
tests = functiontests(localfunctions);
end

function testSCurveReferenceStartsAndEndsAtRest(testCase)
referenceCfg = struct();
referenceCfg.profile = 's_curve_transport';
referenceCfg.waypoints = [0 0 0; 10 0 0];
referenceCfg.heading_mode = 'path_tangent';

startRef = fc_generate_reference(referenceCfg, 0.0, 10.0);
midRef = fc_generate_reference(referenceCfg, 5.0, 10.0);
endRef = fc_generate_reference(referenceCfg, 10.0, 10.0);

verifyEqual(testCase, startRef.position, [0 0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, endRef.position, [10 0 0], 'AbsTol', 1e-9);
verifyEqual(testCase, startRef.velocity, [0 0 0], 'AbsTol', 1e-9);
verifyEqual(testCase, endRef.velocity, [0 0 0], 'AbsTol', 1e-6);
verifyGreaterThan(testCase, midRef.velocity(1), 1.0);
verifyEqual(testCase, midRef.position(1), 5.0, 'AbsTol', 1e-9);
end

function testLinearReferenceRemainsAvailable(testCase)
referenceCfg = struct();
referenceCfg.profile = 'turn_transport';
referenceCfg.waypoints = [0 0 0; 10 0 0];
referenceCfg.heading_mode = 'path_tangent';

ref = fc_generate_reference(referenceCfg, 5.0, 10.0);

verifyEqual(testCase, ref.position, [5 0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, ref.velocity, [1 0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, ref.yaw, 0, 'AbsTol', 1e-12);
end

function testSegmentHoldKeepsWaypointAtRest(testCase)
referenceCfg = struct();
referenceCfg.profile = 's_curve_transport';
referenceCfg.waypoints = [0 0 0; 1 0 0; 1 1 0];
referenceCfg.segment_duration_s = [2; 2];
referenceCfg.segment_start_s = [0; 5];
referenceCfg.segment_end_s = [2; 7];
referenceCfg.segment_hold_s = [3; 0];
referenceCfg.segment_hold_end_s = [5; 7];
referenceCfg.total_duration_s = 7;
referenceCfg.heading_mode = 'path_tangent';

holdRef = fc_generate_reference(referenceCfg, 3.0, referenceCfg.total_duration_s);
moveRef = fc_generate_reference(referenceCfg, 5.5, referenceCfg.total_duration_s);

verifyEqual(testCase, holdRef.position, [1 0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, holdRef.velocity, [0 0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, holdRef.acceleration, [0 0 0], 'AbsTol', 1e-12);
verifyTrue(testCase, holdRef.is_hold);
verifyEqual(testCase, holdRef.segment_index, 1);
verifyGreaterThan(testCase, moveRef.position(2), 0);
verifyFalse(testCase, moveRef.is_hold);
end

function testYawWaypointsInterpolateIndependentlyFromPosition(testCase)
referenceCfg = struct();
referenceCfg.profile = 's_curve_transport';
referenceCfg.waypoints = [0 0 1; 1 0 1; 1 0 1];
referenceCfg.yaw_waypoints_rad = [0; 0; pi / 2];
referenceCfg.segment_duration_s = [2; 4];
referenceCfg.segment_start_s = [0; 3];
referenceCfg.segment_end_s = [2; 7];
referenceCfg.segment_hold_s = [1; 0];
referenceCfg.segment_hold_end_s = [3; 7];
referenceCfg.total_duration_s = 7;
referenceCfg.heading_mode = 'yaw_waypoints';

holdRef = fc_generate_reference(referenceCfg, 2.5, referenceCfg.total_duration_s);
yawingRef = fc_generate_reference(referenceCfg, 5.0, referenceCfg.total_duration_s);
endRef = fc_generate_reference(referenceCfg, 7.0, referenceCfg.total_duration_s);

verifyEqual(testCase, holdRef.position, [1 0 1], 'AbsTol', 1e-12);
verifyEqual(testCase, holdRef.yaw, 0, 'AbsTol', 1e-12);
verifyEqual(testCase, yawingRef.position, [1 0 1], 'AbsTol', 1e-12);
verifyGreaterThan(testCase, yawingRef.yaw, 0.1);
verifyLessThan(testCase, yawingRef.yaw, pi / 2);
verifyEqual(testCase, endRef.yaw, pi / 2, 'AbsTol', 1e-12);
end
