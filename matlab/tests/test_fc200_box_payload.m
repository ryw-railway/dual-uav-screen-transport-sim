function tests = test_fc200_box_payload
tests = functiontests(localfunctions);
end

function testFc200BoxScenarioUsesPubliclyBoundedPayload(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json');

scenario = fc_load_scenario(scenarioPath);
diagnostics = fc_validate_scenario(scenario);

verifyEmpty(testCase, diagnostics.warnings);
verifyEqual(testCase, scenario.vehicle.preset, 'fc200_hypothesis');
verifyEqual(testCase, scenario.vehicle.mass_kg, 98.8, 'AbsTol', 1e-9);
verifyLessThanOrEqual(testCase, scenario.payload.mass_kg, 200.0);
verifyEqual(testCase, scenario.payload.mass_kg, 100.0, 'AbsTol', 1e-9);
verifyEqual(testCase, scenario.payload.shape, 'box');
verifyEqual(testCase, reshape(scenario.payload.size_m, 1, []), [1.6 1.2 0.8], 'AbsTol', 1e-9);
verifyEqual(testCase, scenario.controller.vehicle_tracking, 'px4_self_stabilized_load_transport');
verifyTrue(testCase, fc_controller_self_stabilize_enabled(scenario));
verifyEqual(testCase, scenario.controller.tension_allocator, 'qp_weighted');
end

function testFc200BoxScenarioUsesConservativeDemoLimits(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));

verifyLessThanOrEqual(testCase, scenario.vehicle.dynamics.max_tilt_rad, 15 * pi / 180 + 1e-8);
verifyLessThanOrEqual(testCase, scenario.vehicle.dynamics.max_velocity_mps, 1.5);
verifyLessThanOrEqual(testCase, scenario.vehicle.dynamics.max_accel_mps2, 0.8);
verifyGreaterThanOrEqual(testCase, scenario.payload.angular_damping(1), 2.0);
verifyGreaterThanOrEqual(testCase, scenario.payload.angular_damping(2), 2.0);
verifyTrue(testCase, isfield(scenario.payload, 'max_attitude_rad'));
verifyTrue(testCase, isfield(scenario.payload, 'max_body_rate_rads'));
verifyLessThanOrEqual(testCase, scenario.controller.gains.payload_control_accel_limit_mps2(1), 0.8);
verifyLessThanOrEqual(testCase, scenario.controller.gains.payload_attitude_kp(1), 1.2);
verifyLessThanOrEqual(testCase, scenario.controller.gains.vehicle_velocity_kp(1), 0.7);
verifyLessThanOrEqual(testCase, scenario.controller.gains.vehicle_attitude_kp(1), 4.5);
verifyLessThanOrEqual(testCase, scenario.reference.max_speed_mps, 0.22);
verifyLessThanOrEqual(testCase, scenario.reference.max_accel_mps2, 0.06);
verifyEqual(testCase, string(scenario.disturbance.wind_mode), "steady");
verifyEqual(testCase, reshape(scenario.disturbance.wind_base_mps, 1, []), [0 0 0], 'AbsTol', 1e-12);
end

function testBoxAttachmentPointsAreUniqueTopCorners(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end

expected = [
    0.8 0.6 0.4
    0.8 -0.6 0.4
    -0.8 0.6 0.4
    -0.8 -0.6 0.4
];

verifyEqual(testCase, attachPoints, expected, 'AbsTol', 1e-9);
verifyEqual(testCase, size(unique(attachPoints, 'rows'), 1), 4);
verifyEqual(testCase, attachPoints(:, 3), repmat(scenario.payload.size_m(3) / 2, 4, 1), 'AbsTol', 1e-9);
end

function testSimulatedCablesConnectToCorrespondingBoxCorners(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
scenario.solver.t_end_s = 0.5;
scenario.solver.max_t_end_s = 0.5;
scenario.solver.dt_s = 0.1;
scenario.solver.stop_condition = 'fixed_time';

result = fc_simulate_scenario(scenario);
attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end

for sampleIndex = 1:size(result.payloadPosition, 1)
    for uavIndex = 1:scenario.vehicle.count
        euler = result.payloadEulerRad(sampleIndex, :);
        roll = euler(1); pitch = euler(2); yaw = euler(3);
        cr = cos(roll); sr = sin(roll); cp = cos(pitch); sp = sin(pitch); cy = cos(yaw); sy = sin(yaw);
        rotation = [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr;
                    sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr;
                    -sp, cp*sr, cp*cr];
        com = [0 0 0];
        if isfield(scenario.payload, 'center_of_mass_body_m')
            com = reshape(scenario.payload.center_of_mass_body_m, 1, []);
        end
        attachment = result.payloadPosition(sampleIndex, :) + (rotation * (attachPoints(uavIndex, :) - com)')';
        uavPosition = reshape(result.uavPosition(sampleIndex, uavIndex, :), 1, []);
        verifyLessThanOrEqual(testCase, norm(uavPosition - attachment), scenario.cables.length_m + 1e-6);
    end
end
end

function testDefaultResearchSuiteUsesFc200BoxScenario(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPaths = fc_default_research_scenario_paths(rootDir);
names = strings(numel(scenarioPaths), 1);
for index = 1:numel(scenarioPaths)
    scenario = fc_load_scenario(scenarioPaths{index});
    names(index) = string(scenario.meta.name);
end

verifyTrue(testCase, any(names == "dual_screen_rigid_transport"));
verifyFalse(testCase, any(names == "fc200_box_lift_100kg"));
verifyFalse(testCase, any(names == "fault_derate_fc200_hypothesis"));
end

function testPayloadBoxRendererReturnsGraphics(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

handles = fc_render_payload_box(ax, [0 0 1], [0 0 0], scenario, struct('ShowLabels', false));

verifyNotEmpty(testCase, handles);
verifyTrue(testCase, all(cellfun(@isgraphics, handles)));
end
