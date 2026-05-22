function tests = test_app_visual_and_safety_helpers
tests = functiontests(localfunctions);
end

function testLegacyPayloadRendersAsInferredBox(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

handles = fc_render_payload_box(ax, [0 0 1], [0 0 0], scenario, struct('ShowLabels', false));

verifyNotEmpty(testCase, handles);
verifyTrue(testCase, all(cellfun(@isgraphics, handles)));
patchHandle = handles{1};
vertices = patchHandle.Vertices;
attachmentTopZ = max(scenario.payload.attach_points_body_m(:, 3)) + 1;
verifyLessThanOrEqual(testCase, max(vertices(:, 3)), attachmentTopZ + 1e-9);
verifyGreaterThan(testCase, range(vertices(:, 1)), 0.5);
verifyGreaterThan(testCase, range(vertices(:, 2)), 0.5);
verifyGreaterThan(testCase, range(vertices(:, 3)), 0.2);
end

function testUavSafetyMarginsForFc200BoxScenario(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
scenario.solver.t_end_s = 2.0;
scenario.solver.max_t_end_s = 2.0;
scenario.solver.dt_s = 0.1;
scenario.solver.stop_condition = 'fixed_time';

result = fc_simulate_scenario(scenario);
[minUavDistance, minPayloadDistance] = localSafetyMargins(result, scenario);

verifyGreaterThan(testCase, minUavDistance, 0.4);
verifyGreaterThan(testCase, minPayloadDistance, -0.12);
end

function testFrameStrideKeepsSliderPreviewLightweight(testCase)
verifyEqual(testCase, fc_app_preview_stride(10), 1);
verifyGreaterThanOrEqual(testCase, fc_app_preview_stride(300), 2);
verifyGreaterThanOrEqual(testCase, fc_app_preview_stride(1000), 6);
end

function testUpdateVehicleModelUpdatesHandlesInPlace(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

visualScale = fc_uav_visual_scale(scenario);
position = [0 0 1];
euler = [0 0 0];
handles = fc_render_vehicle_model(ax, position, euler, visualScale, 0.0);
nInitial = numel(handles);
verifyGreaterThan(testCase, nInitial, 10);

for frame = 1:10
    pos = [0.1*frame 0.05*frame 1+0.02*frame];
    eul = [0.02*frame -0.01*frame 0.03*frame];
    handles = fc_update_vehicle_model(ax, handles, pos, eul, visualScale, 0.3);
    verifyEqual(testCase, numel(handles), nInitial);
    verifyTrue(testCase, all(isgraphics(handles)));
end
end

function testBoxCornerScatterKeepsSizeDataConsistent(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

attachPoints = scenario.payload.attach_points_body_m;
x = attachPoints(:, 1)';
y = attachPoints(:, 2)';
z = attachPoints(:, 3)';
s = scatter3(ax, nan(1,4), nan(1,4), nan(1,4), 36, 'filled', 'SizeData', 36*ones(1,4));
set(s, 'XData', x, 'YData', y, 'ZData', z, 'SizeData', 36*ones(1,4));
verifyEqual(testCase, numel(s.SizeData), 4);
verifyEqual(testCase, s.SizeData(:), 36*ones(4,1));
end

function testUavModelCellArrayHandlesAllFourUavs(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));
figureHandle = figure('Visible', 'off');
cleanup = onCleanup(@() close(figureHandle));
ax = axes(figureHandle);

visualScale = fc_uav_visual_scale(scenario);
modelHandles = cell(4, 1);
for k = 1:4
    pos = [k 0 k];
    eul = [0 0 0];
    modelHandles{k} = fc_render_vehicle_model(ax, pos, eul, visualScale, 0.5);
end

for k = 1:4
    verifyNotEmpty(testCase, modelHandles{k});
    verifyTrue(testCase, all(isgraphics(modelHandles{k})));
    pos = [k+1 0 k+1];
    eul = [0.1*k 0 0];
    modelHandles{k} = fc_update_vehicle_model(ax, modelHandles{k}, pos, eul, visualScale, 0.6);
    verifyTrue(testCase, all(isgraphics(modelHandles{k})));
end
end

function [minUavDistance, minPayloadDistance] = localSafetyMargins(result, scenario)
minUavDistance = inf;
minPayloadDistance = inf;
payloadRadius = 0.5 * norm(reshape(scenario.payload.size_m, 1, []));

for sampleIndex = 1:size(result.uavPosition, 1)
    uavPoints = squeeze(result.uavPosition(sampleIndex, :, :));
    for first = 1:size(uavPoints, 1)
        minPayloadDistance = min(minPayloadDistance, norm(uavPoints(first, :) - result.payloadPosition(sampleIndex, :)) - payloadRadius);
        for second = first + 1:size(uavPoints, 1)
            minUavDistance = min(minUavDistance, norm(uavPoints(first, :) - uavPoints(second, :)));
        end
    end
end
end
