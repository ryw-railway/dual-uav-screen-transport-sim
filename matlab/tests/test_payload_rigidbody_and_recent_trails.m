function tests = test_payload_rigidbody_and_recent_trails
tests = functiontests(localfunctions);
end

function testCableAttachmentWorldFollowsPayloadEuler(testCase)
scenario = localScenario();
payloadState = struct( ...
    'position', [0 0 1], ...
    'velocity', [0 0 0], ...
    'euler', [0 0 pi / 2], ...
    'bodyRate', [0 0 0]);
uavStates = zeros(4, 12);
uavStates(:, 1:3) = [
    0 1 5
    0 -1 5
    -1 0 5
    1 0 5
];

coupling = fc_compute_cable_forces(payloadState, uavStates, scenario);

expectedFirst = payloadState.position + [-0.6 0.8 0.4];
verifyEqual(testCase, coupling.attachmentWorldM(1, :), expectedFirst, 'AbsTol', 1e-9);
unrotatedFirst = payloadState.position + scenario.payload.attach_points_body_m(1, :);
verifyGreaterThan(testCase, norm(coupling.attachmentWorldM(1, :) - unrotatedFirst), 1e-6);
end

function testSimulationExportsPayloadRigidBodyFields(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
scenario.solver.t_end_s = 0.25;
scenario.solver.max_t_end_s = 0.25;
scenario.solver.dt_s = 0.05;
scenario.solver.stop_condition = 'fixed_time';

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result, 'payloadEulerRad'));
verifyTrue(testCase, isfield(result, 'payloadBodyRateRadS'));
verifyTrue(testCase, isfield(result, 'payloadCenterOfMassPosition'));
verifyTrue(testCase, isfield(result, 'desiredPosition'));
verifyEqual(testCase, size(result.payloadEulerRad), [numel(result.time), 3]);
verifyEqual(testCase, result.payloadCenterOfMassPosition, result.payloadPosition, 'AbsTol', 1e-12);
verifyEqual(testCase, result.desiredPosition, result.referencePosition, 'AbsTol', 1e-12);
verifyFalse(testCase, any(isnan(result.payloadEulerRad(:))));
verifyFalse(testCase, any(isinf(result.payloadBodyRateRadS(:))));
end

function testRecentTrailIndicesReturnPastTwoSeconds(testCase)
time = (0:0.5:5)';
indices = fc_recent_trail_indices(time, 9, 2.0);

verifyEqual(testCase, time(indices(1)), 2.0);
verifyEqual(testCase, time(indices(end)), 4.0);
verifyLessThanOrEqual(testCase, time(indices(end)) - time(indices(1)), 2.0);
end

function testPayloadRendererAddsCenterOfMassMarker(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

handles = fc_render_payload_box(ax, [0 0 1], [0.1 0.2 0.3], scenario, struct('ShowLabels', false, 'ShowCenterOfMass', true));

verifyGreaterThanOrEqual(testCase, numel(handles), 3);
verifyTrue(testCase, any(cellfun(@(h) isa(h, 'matlab.graphics.chart.primitive.Scatter'), handles)));
end

function scenario = localScenario()
scenario = struct();
scenario.vehicle = struct('count', 4);
scenario.payload = struct();
scenario.payload.mass_kg = 100;
scenario.payload.inertia_kgm2 = [17.33 26.67 33.33];
scenario.payload.attach_points_body_m = [
    0.8 0.6 0.4
    0.8 -0.6 0.4
    -0.8 0.6 0.4
    -0.8 -0.6 0.4
];
scenario.payload.center_of_mass_body_m = [0 0 0];
scenario.cables = struct('length_m', 4.0, 'min_tension_n', 20.0, 'max_tension_n', 1200.0, 'damping_gain', 0.24);
scenario.formation = struct('anchors_body_m', scenario.payload.attach_points_body_m);
end
