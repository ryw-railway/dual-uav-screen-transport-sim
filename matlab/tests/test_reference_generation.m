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
