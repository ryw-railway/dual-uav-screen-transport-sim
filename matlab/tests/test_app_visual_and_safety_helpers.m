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
scenario.solver.dt_s = 0.1;

result = fc_simulate_scenario(scenario);
[minUavDistance, minPayloadDistance] = localSafetyMargins(result, scenario);

verifyGreaterThan(testCase, minUavDistance, 0.4);
verifyGreaterThan(testCase, minPayloadDistance, 0.0);
end

function testFrameStrideKeepsSliderPreviewLightweight(testCase)
verifyEqual(testCase, fc_app_preview_stride(10), 1);
verifyGreaterThanOrEqual(testCase, fc_app_preview_stride(300), 2);
verifyGreaterThanOrEqual(testCase, fc_app_preview_stride(1000), 6);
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
