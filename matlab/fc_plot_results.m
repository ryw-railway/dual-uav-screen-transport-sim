function exported = fc_plot_results(result, scenario, figDir)
%FC_PLOT_RESULTS Generate Chinese and English summary figures.

if ~isfolder(figDir)
    mkdir(figDir);
end

exported = struct();
exported.languages = ["cn", "en"];
exported.files = strings(1, numel(exported.languages));

exported.files(1) = localPlotSummary(result, scenario, figDir, "cn", "summary_cn.png");
exported.files(2) = localPlotSummary(result, scenario, figDir, "en", "summary_en.png");
exported.legacy_file = fullfile(figDir, 'summary.png');
copyfile(exported.files(2), exported.legacy_file);
end

function outputFile = localPlotSummary(result, scenario, figDir, language, fileName)
labels = localLabels(language, scenario);
desiredPosition = localDesiredPosition(result);
uavPositions = localUavPositions(result, scenario);

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1320, 900]);
tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

ax = nexttile;
referenceLine = plot3(ax, desiredPosition(:, 1), desiredPosition(:, 2), desiredPosition(:, 3), '--', ...
    'LineWidth', 1.5, 'Color', [0.18 0.28 0.78], 'DisplayName', labels.referenceTrajectory);
hold(ax, 'on');
waypointHandles = localPlotWaypoints(ax, scenario, labels);
payloadLine = plot3(ax, result.payloadPosition(:, 1), result.payloadPosition(:, 2), result.payloadPosition(:, 3), ...
    'LineWidth', 2.0, 'Color', [0.10 0.55 0.20], 'DisplayName', labels.displayScreenTrajectory);
uavLines = localPlotUavHistories(ax, uavPositions, language);
grid(ax, 'on');
xlabel(ax, labels.xAxis);
ylabel(ax, labels.yAxis);
zlabel(ax, labels.zAxis);
title(ax, labels.trajectoryTitle);
legendHandles = [referenceLine, waypointHandles, payloadLine, uavLines(:)'];
legend(ax, legendHandles(isgraphics(legendHandles)), 'Location', 'best');

ax = nexttile;
positionError = vecnorm(result.payloadPosition - desiredPosition, 2, 2);
plot(ax, result.time, positionError, 'LineWidth', 1.8, 'Color', [0.14, 0.42, 0.70], ...
    'DisplayName', labels.positionError);
grid(ax, 'on');
xlabel(ax, labels.timeAxis);
ylabel(ax, labels.positionErrorYAxis);
title(ax, labels.positionErrorTitle);

ax = nexttile;
actualTiltDeg = result.swingAngleRad * 180 / pi;
plot(ax, result.time, actualTiltDeg, 'LineWidth', 1.8, 'DisplayName', labels.actualTilt);
hold(ax, 'on');
if isfield(result, 'payloadEulerPreLimitRad') && ~isempty(result.payloadEulerPreLimitRad)
    preLimitTiltDeg = vecnorm(localWrapAngle(result.payloadEulerPreLimitRad(:, 1:2)), 2, 2) * 180 / pi;
    plot(ax, result.time, preLimitTiltDeg, '--', 'LineWidth', 1.2, ...
        'Color', [0.75, 0.25, 0.18], 'DisplayName', labels.preLimitTilt);
    legend(ax, 'Location', 'best');
end
grid(ax, 'on');
xlabel(ax, labels.timeAxis);
ylabel(ax, labels.tiltYAxis);
title(ax, labels.tiltTitle);

ax = nexttile;
plot(ax, result.time, result.vehicleThrustRatio, 'LineWidth', 1.2);
grid(ax, 'on');
xlabel(ax, labels.timeAxis);
ylabel(ax, labels.thrustYAxis);
title(ax, labels.thrustTitle);
legend(ax, localUavSeriesLabels(language, size(result.vehicleThrustRatio, 2), labels.thrustLegendSuffix), ...
    'Location', 'best');

ax = nexttile;
plot(ax, result.time, result.tensions, 'LineWidth', 1.2);
grid(ax, 'on');
xlabel(ax, labels.timeAxis);
ylabel(ax, labels.tensionYAxis);
title(ax, labels.tensionTitle);
legend(ax, localUavSeriesLabels(language, size(result.tensions, 2), labels.tensionLegendSuffix), ...
    'Location', 'best');

ax = nexttile;
plot(ax, result.time, result.payloadPosition(:, 3), 'LineWidth', 1.8, ...
    'Color', [0.25, 0.55, 0.22], 'DisplayName', labels.actualAltitude);
hold(ax, 'on');
plot(ax, result.time, desiredPosition(:, 3), '--', 'LineWidth', 1.3, ...
    'Color', [0.35, 0.35, 0.35], 'DisplayName', labels.referenceAltitude);
grid(ax, 'on');
xlabel(ax, labels.timeAxis);
ylabel(ax, labels.altitudeYAxis);
title(ax, labels.altitudeTitle);
legend(ax, 'Location', 'best');

outputFile = fullfile(figDir, fileName);
exportgraphics(fig, outputFile, 'Resolution', 180);
close(fig);
end

function labels = localLabels(language, scenario)
isChinese = language == "cn";
labels = struct();
if isChinese
    labels.referenceTrajectory = '期望轨迹';
    labels.waypointConnection = '航点连线';
    labels.waypoints = '航点';
    labels.takeoffLandingPoint = '起降点';
    labels.displayScreenTrajectory = '显示屏质心实际轨迹';
    labels.xAxis = 'X 位置 (m)';
    labels.yAxis = 'Y 位置 (m)';
    labels.zAxis = 'Z 高度 (m)';
    labels.timeAxis = '时间 (s)';
    labels.trajectoryTitle = '显示屏质心三维轨迹与无人机历史轨迹';
    labels.positionError = '显示屏质心位置误差';
    labels.positionErrorYAxis = '位置误差 (m)';
    labels.positionErrorTitle = '显示屏质心跟踪误差';
    labels.actualTilt = '实际显示倾角';
    labels.preLimitTilt = '软限幅前显示倾角';
    labels.tiltYAxis = localTiltYAxisLabel(scenario, language);
    labels.tiltTitle = localTiltPlotTitle(scenario, language);
    labels.thrustYAxis = '推力占最大推力比例';
    labels.thrustTitle = '无人机推力使用比例';
    labels.thrustLegendSuffix = '推力比例';
    labels.tensionYAxis = '吊索张力 (N)';
    labels.tensionTitle = '各无人机吊索张力';
    labels.tensionLegendSuffix = '吊索张力';
    labels.actualAltitude = '显示屏实际高度';
    labels.referenceAltitude = '期望高度';
    labels.altitudeYAxis = '高度 (m)';
    labels.altitudeTitle = '显示屏高度与降落过程';
else
    labels.referenceTrajectory = 'Reference trajectory';
    labels.waypointConnection = 'Waypoint connection line';
    labels.waypoints = 'Waypoints';
    labels.takeoffLandingPoint = 'Takeoff and landing point';
    labels.displayScreenTrajectory = 'Display screen center-of-mass trajectory';
    labels.xAxis = 'X position (m)';
    labels.yAxis = 'Y position (m)';
    labels.zAxis = 'Z height (m)';
    labels.timeAxis = 'Time (s)';
    labels.trajectoryTitle = 'Display Screen Center-of-Mass and UAV Historical Trajectories';
    labels.positionError = 'Display screen center-of-mass position error';
    labels.positionErrorYAxis = 'Position error (m)';
    labels.positionErrorTitle = 'Display Screen Center-of-Mass Tracking Error';
    labels.actualTilt = 'Actual display screen tilt';
    labels.preLimitTilt = 'Display screen tilt before soft-limit check';
    labels.tiltYAxis = localTiltYAxisLabel(scenario, language);
    labels.tiltTitle = localTiltPlotTitle(scenario, language);
    labels.thrustYAxis = 'Ratio to maximum thrust';
    labels.thrustTitle = 'UAV Thrust Usage Ratio';
    labels.thrustLegendSuffix = 'thrust ratio';
    labels.tensionYAxis = 'Cable tension (N)';
    labels.tensionTitle = 'Cable Tension for Each UAV';
    labels.tensionLegendSuffix = 'cable tension';
    labels.actualAltitude = 'Actual display screen altitude';
    labels.referenceAltitude = 'Reference altitude';
    labels.altitudeYAxis = 'Altitude (m)';
    labels.altitudeTitle = 'Display Screen Altitude During Transport and Landing';
end
end

function handles = localPlotWaypoints(ax, scenario, labels)
handles = gobjects(1, 3);
waypoints = localReferenceWaypoints(scenario);
if isempty(waypoints)
    handles = gobjects(1, 0);
    return;
end
markerZ = waypoints(:, 3) + 0.03;
handles(1) = plot3(ax, waypoints(:, 1), waypoints(:, 2), markerZ, '-', ...
    'Color', [0.18 0.28 0.78], 'LineWidth', 1.5, 'DisplayName', labels.waypointConnection);
handles(2) = scatter3(ax, waypoints(:, 1), waypoints(:, 2), markerZ, 46, ...
    [1.0 0.78 0.12], 'filled', 'Marker', 'o', ...
    'MarkerEdgeColor', [0.15 0.10 0.02], 'DisplayName', labels.waypoints);
takeoffLanding = waypoints(1, :);
handles(3) = scatter3(ax, takeoffLanding(1), takeoffLanding(2), takeoffLanding(3) + 0.06, 130, ...
    [0.86 0.08 0.10], 'filled', 'Marker', 'p', ...
    'MarkerEdgeColor', [0.15 0.02 0.02], 'LineWidth', 1.0, ...
    'DisplayName', labels.takeoffLandingPoint);
end

function handles = localPlotUavHistories(ax, uavPositions, language)
uavCount = size(uavPositions, 2);
handles = gobjects(1, uavCount);
for uavIndex = 1:uavCount
    label = localUavHistoryLabel(language, uavIndex);
    handles(uavIndex) = plot3(ax, squeeze(uavPositions(:, uavIndex, 1)), ...
        squeeze(uavPositions(:, uavIndex, 2)), squeeze(uavPositions(:, uavIndex, 3)), ...
        '-', 'Color', localUavTrailColor(uavIndex), 'LineWidth', 1.2, 'DisplayName', label);
end
end

function label = localUavHistoryLabel(language, uavIndex)
if language == "cn"
    label = sprintf('UAV%d历史轨迹', uavIndex);
else
    label = sprintf('UAV%d historical trajectory', uavIndex);
end
end

function labels = localUavSeriesLabels(language, count, suffix)
labels = cell(1, count);
for index = 1:count
    if language == "cn"
        labels{index} = sprintf('UAV%d%s', index, suffix);
    else
        labels{index} = sprintf('UAV%d %s', index, suffix);
    end
end
end

function label = localTiltYAxisLabel(scenario, language)
if localPassiveCablePayload(scenario)
    if language == "cn"
        label = '显示屏倾角 (deg)';
    else
        label = 'Display screen tilt (deg)';
    end
else
    if language == "cn"
        label = '载荷摆角 (deg)';
    else
        label = 'Payload swing angle (deg)';
    end
end
end

function titleText = localTiltPlotTitle(scenario, language)
if localPassiveCablePayload(scenario)
    if language == "cn"
        titleText = '显示屏横滚/俯仰倾角';
    else
        titleText = 'Display Screen Roll and Pitch Tilt';
    end
    return;
end
mode = 'none';
if isfield(scenario, 'controller') && isfield(scenario.controller, 'anti_swing_mode') && ...
        ~isempty(scenario.controller.anti_swing_mode)
    mode = char(string(scenario.controller.anti_swing_mode));
end
if language == "cn"
    titleText = sprintf('载荷摆角，消摆模式：%s', mode);
else
    titleText = sprintf('Payload Swing Angle, Anti-Swing Mode: %s', mode);
end
end

function desiredPosition = localDesiredPosition(result)
if isfield(result, 'desiredPosition') && ~isempty(result.desiredPosition)
    desiredPosition = result.desiredPosition;
else
    desiredPosition = result.referencePosition;
end
end

function uavPositions = localUavPositions(result, scenario)
if isfield(result, 'uavPosition') && ~isempty(result.uavPosition)
    uavPositions = result.uavPosition;
elseif isfield(result, 'vehiclePosition') && ~isempty(result.vehiclePosition)
    uavPositions = result.vehiclePosition;
else
    anchors = scenario.formation.anchors_body_m;
    if iscell(anchors)
        anchors = cell2mat(anchors);
    end
    uavPositions = zeros(size(result.payloadPosition, 1), size(anchors, 1), 3);
    for idx = 1:size(result.payloadPosition, 1)
        uavPositions(idx, :, :) = anchors + result.payloadPosition(idx, :);
    end
end
end

function waypoints = localReferenceWaypoints(scenario)
waypoints = zeros(0, 3);
if isfield(scenario, 'reference') && isfield(scenario.reference, 'waypoints')
    waypoints = scenario.reference.waypoints;
    if iscell(waypoints)
        waypoints = cell2mat(waypoints);
    end
    waypoints = double(waypoints);
end
end

function color = localUavTrailColor(index)
palette = [
    0.10 0.34 0.82
    0.85 0.32 0.12
    0.20 0.58 0.25
    0.55 0.25 0.72
];
color = palette(mod(index - 1, size(palette, 1)) + 1, :);
end

function tf = localPassiveCablePayload(scenario)
tf = isfield(scenario, 'controller') && isfield(scenario.controller, 'payload_tracking') && ...
    strcmp(char(string(scenario.controller.payload_tracking)), 'passive_cable_metrics_only');
end

function wrapped = localWrapAngle(angleValue)
wrapped = mod(angleValue + pi, 2 * pi) - pi;
end
