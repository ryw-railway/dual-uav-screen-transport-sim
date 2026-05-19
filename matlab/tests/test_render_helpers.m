function tests = test_render_helpers
tests = functiontests(localfunctions);
end

function testVehicleAndObstacleRenderHelpersDoNotError(testCase)
fig = figure('Visible', 'off');
cleanup = onCleanup(@() close(fig));
ax = axes(fig);
hold(ax, 'on');

vehicleHandles = fc_render_vehicle_model(ax, [1 2 3], [0.1 -0.1 0.2], 0.6, 0.7);
obstacles = struct('type', 'slit_gate', 'center_m', [2 0 1], 'normal_axis', 'x', ...
    'half_width_m', 1.0, 'half_height_m', 1.2, 'plane_tolerance_m', 0.5);
obstacleHandles = fc_render_scene_obstacles(ax, obstacles);

verifyNotEmpty(testCase, vehicleHandles);
verifyNotEmpty(testCase, obstacleHandles);
end

function testRenderHelpersIgnoreDeletedAxes(testCase)
fig = figure('Visible', 'off');
ax = axes(fig);
delete(ax);
cleanup = onCleanup(@() close(fig));

vehicleHandles = fc_render_vehicle_model(ax, [0 0 1], [0 0 0], 0.5, 0.3);
obstacleHandles = fc_render_scene_obstacles(ax, struct([]));

verifyEmpty(testCase, vehicleHandles);
verifyEmpty(testCase, obstacleHandles);
end
