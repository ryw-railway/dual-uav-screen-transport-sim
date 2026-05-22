function tests = test_visual_scale_and_turn_smoothing
tests = functiontests(localfunctions);
end

function testFc200VisualRadiusStaysInsideSafetyRadius(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));

[~, visualRadius] = fc_uav_visual_scale(scenario);

verifyLessThanOrEqual(testCase, visualRadius, 0.42 * scenario.vehicle.dynamics.min_uav_separation_m + 1e-9);
verifyEqual(testCase, visualRadius, scenario.vehicle.visual.radius_m, 'AbsTol', 1e-9);
end

function testFc200DefaultTiltLimitIsFifteenDegrees(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
vehicleState = struct('position', [0 0 2], 'velocity', [0 0 0], 'euler', [0 0 0], 'bodyRate', [0 0 0]);
target = struct( ...
    'position_sp', [80 0 2], ...
    'velocity_sp', [0 0 0], ...
    'yaw_sp', 0, ...
    'dt_s', 0.02, ...
    'controller_integral', [0 0 0], ...
    'control_mode', 'load_transport');

command = fc_vehicle_controller(vehicleState, target, scenario, 1, 0);

verifyEqual(testCase, scenario.vehicle.dynamics.max_tilt_rad, deg2rad(15), 'AbsTol', 1e-8);
verifyLessThanOrEqual(testCase, max(abs(command.attitude_setpoint_rad(1:2))), deg2rad(15) + 1e-8);
end

function testVehicleRendererUsesEulerInsteadOfFlattening(testCase)
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

levelHandles = fc_render_vehicle_model(ax, [0 0 1], [0 0 0], 0.5, 0.3);
tiltedHandles = fc_render_vehicle_model(ax, [0 0 1], [0 deg2rad(12) 0], 0.5, 0.3);

levelArmZ = get(levelHandles(1), 'ZData');
tiltedArmZ = get(tiltedHandles(1), 'ZData');

verifyLessThan(testCase, max(levelArmZ) - min(levelArmZ), 1e-10);
verifyGreaterThan(testCase, max(tiltedArmZ) - min(tiltedArmZ), 0.05);
end

function testReferenceVelocityHonorsSpeedCapNearTurn(testCase)
referenceCfg = struct();
referenceCfg.profile = 's_curve_transport';
referenceCfg.waypoints = [0 0 0; 10 0 0; 10 10 0];
referenceCfg.max_speed_mps = 1.0;
referenceCfg.corner_blend_fraction = 0.25;

straightRef = fc_generate_reference(referenceCfg, 5.0, 20.0);
cornerRef = fc_generate_reference(referenceCfg, 9.5, 20.0);

verifyLessThanOrEqual(testCase, norm(straightRef.velocity), referenceCfg.max_speed_mps + 1e-9);
verifyLessThan(testCase, norm(cornerRef.velocity), norm(straightRef.velocity));
end

function testPathTangentYawBlendsAcrossCorners(testCase)
referenceCfg = struct();
referenceCfg.profile = 's_curve_transport';
referenceCfg.waypoints = [0 0 0; 10 0 0; 10 10 0];
referenceCfg.max_speed_mps = 1.0;
referenceCfg.corner_blend_fraction = 0.20;
referenceCfg.heading_mode = 'path_tangent';
referenceCfg.yaw_blend_fraction = 0.25;

beforeCorner = fc_generate_reference(referenceCfg, 9.5, 20.0);
afterCorner = fc_generate_reference(referenceCfg, 10.5, 20.0);

verifyGreaterThan(testCase, beforeCorner.yaw, 5 * pi / 180);
verifyLessThan(testCase, beforeCorner.yaw, 90 * pi / 180);
verifyGreaterThan(testCase, afterCorner.yaw, 0);
verifyLessThan(testCase, afterCorner.yaw, 85 * pi / 180);
end
