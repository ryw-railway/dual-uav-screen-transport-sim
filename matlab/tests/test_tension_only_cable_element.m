function tests = test_tension_only_cable_element
tests = functiontests(localfunctions);
end

function testSlackCableProducesZeroTension(testCase)
cable = struct('l0', 2.0, 'k', 120.0, 'c', 8.0);

[forceOnA, forceOnB, state] = fc_compute_cable_element_force( ...
    [0 0 0], [0 0 0], [1.5 0 0], [0 0 0], cable);

verifyEqual(testCase, state.tension, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, forceOnA, [0 0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, forceOnB, [0 0 0], 'AbsTol', 1e-12);
verifyFalse(testCase, state.is_taut);
end

function testStretchedCableProducesHookeTension(testCase)
cable = struct('l0', 2.0, 'k', 120.0, 'c', 8.0);

[forceOnA, forceOnB, state] = fc_compute_cable_element_force( ...
    [0 0 0], [0 0 0], [2.25 0 0], [0 0 0], cable);

verifyEqual(testCase, state.current_length, 2.25, 'AbsTol', 1e-12);
verifyEqual(testCase, state.elongation, 0.25, 'AbsTol', 1e-12);
verifyEqual(testCase, state.tension, 30.0, 'AbsTol', 1e-12);
verifyEqual(testCase, forceOnA, [30 0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, forceOnB, [-30 0 0], 'AbsTol', 1e-12);
verifyTrue(testCase, state.is_taut);
end

function testNegativeDampingTensionIsClippedToZero(testCase)
cable = struct('l0', 2.0, 'k', 100.0, 'c', 80.0);

[forceOnA, forceOnB, state] = fc_compute_cable_element_force( ...
    [0 0 0], [0 0 0], [2.1 0 0], [-1 0 0], cable);

verifyEqual(testCase, state.tension, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, forceOnA, [0 0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, forceOnB, [0 0 0], 'AbsTol', 1e-12);
verifyFalse(testCase, state.is_taut);
end

function testStiffnessCanBeDerivedFromYoungsModulusAndArea(testCase)
cable = struct('l0', 2.0, 'E', 1.0e9, 'A', 2.0e-6, 'c', 0.0);

[~, ~, state] = fc_compute_cable_element_force( ...
    [0 0 0], [0 0 0], [2.1 0 0], [0 0 0], cable);

verifyEqual(testCase, state.stiffness_npm, 1000.0, 'AbsTol', 1e-9);
verifyEqual(testCase, state.tension, 100.0, 'AbsTol', 1e-9);
end

function testExplicitDampingOverridesDampingGain(testCase)
cable = struct('l0', 2.0, 'k', 100.0, 'damping_gain', 5.0, 'damping_nsm', 12.0);

[~, ~, state] = fc_compute_cable_element_force( ...
    [0 0 0], [0 0 0], [2.1 0 0], [1 0 0], cable);

verifyEqual(testCase, state.damping_nsm, 12.0, 'AbsTol', 1e-12);
verifyEqual(testCase, state.tension, 22.0, 'AbsTol', 1e-12);
end

function testEngagementSmoothingSoftensSmallRetension(testCase)
sharpCable = struct('l0', 2.0, 'k', 1000.0, 'c', 0.0);
smoothCable = struct('l0', 2.0, 'k', 1000.0, 'c', 0.0, 'engagement_smoothing_m', 0.08);

[~, ~, sharpState] = fc_compute_cable_element_force( ...
    [0 0 0], [0 0 0], [2.02 0 0], [0 0 0], sharpCable);
[~, ~, smoothState] = fc_compute_cable_element_force( ...
    [0 0 0], [0 0 0], [2.02 0 0], [0 0 0], smoothCable);

verifyLessThan(testCase, smoothState.tension, sharpState.tension);
verifyGreaterThan(testCase, smoothState.tension, 0.0);
end
