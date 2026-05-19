function tests = test_coupled_cable_dynamics
tests = functiontests(localfunctions);
end

function testCableForcesAreActionReactionPairs(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));

[payloadState, uavStates] = localSuspendedState(scenario, 1.25);
coupling = fc_compute_cable_forces(payloadState, uavStates, scenario);

verifySize(testCase, coupling.payloadForcesN, [4 3]);
verifySize(testCase, coupling.uavForcesN, [4 3]);
verifyGreaterThan(testCase, min(coupling.tensionsN), scenario.cables.min_tension_n - 1e-9);
verifyLessThanOrEqual(testCase, max(coupling.tensionsN), scenario.cables.max_tension_n + 1e-9);
verifyEqual(testCase, coupling.payloadForcesN + coupling.uavForcesN, zeros(4, 3), 'AbsTol', 1e-9);
verifyGreaterThan(testCase, coupling.payloadForcesN(:, 3), 0);
end

function testUavMotionChangesCableForceGeometry(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));

[payloadState, uavStates] = localSuspendedState(scenario, 1.15);
baseline = fc_compute_cable_forces(payloadState, uavStates, scenario);

uavStatesShifted = uavStates;
uavStatesShifted(1, 1) = uavStatesShifted(1, 1) + 0.4;
shifted = fc_compute_cable_forces(payloadState, uavStatesShifted, scenario);

verifyGreaterThan(testCase, norm(shifted.directions(1, :) - baseline.directions(1, :)), 1e-6);
verifyGreaterThan(testCase, norm(shifted.payloadForcesN(1, :) - baseline.payloadForcesN(1, :)), 1e-6);
end

function [payloadState, uavStates] = localSuspendedState(scenario, cableStretch)
anchors = scenario.formation.anchors_body_m;
if iscell(anchors)
    anchors = cell2mat(anchors);
end
payloadState.position = [0 0 1.0];
payloadState.velocity = [0 0 0];

uavStates = zeros(scenario.vehicle.count, 12);
for index = 1:scenario.vehicle.count
    uavStates(index, 1:3) = payloadState.position + anchors(index, :) + [0 0 cableStretch];
end
end
