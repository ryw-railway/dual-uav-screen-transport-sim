function metadata = fc_export_animation(result, scenario, outputPath)
%FC_EXPORT_ANIMATION Export an English-labeled GIF animation.

uavPositions = localUavPositions(result, scenario);
allVehiclePoints = reshape(uavPositions, [], 3);

desiredPosition = localDesiredPosition(result);
waypoints = localReferenceWaypoints(scenario);
allPoints = [result.payloadPosition; desiredPosition; waypoints; allVehiclePoints; 0 0 0];
mins = min(allPoints, [], 1);
maxs = max(allPoints, [], 1);
ranges = maxs - mins;
margin = max(ranges * 0.08, [1 1 1]);

xlimValues = [mins(1) - margin(1), maxs(1) + margin(1)];
ylimValues = [mins(2) - margin(2), maxs(2) + margin(2)];
zlimValues = [min(0, mins(3) - margin(3) * 0.2), maxs(3) + margin(3)];

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1080, 760]);
ax = axes(fig);
hold(ax, 'on');
grid(ax, 'on');
view(ax, 35, 24);
axis(ax, 'equal');
xlabel(ax, 'X position (m)');
ylabel(ax, 'Y position (m)');
zlabel(ax, 'Z height (m)');
titleText = 'Dual-UAV Rigid Screen Transport';
title(ax, titleText);
xlim(ax, xlimValues);
ylim(ax, ylimValues);
zlim(ax, zlimValues);

phaseBox = annotation(fig, 'textbox', [0.045 0.915 0.54 0.055], ...
    'String', 'Phase: Transport', ...
    'EdgeColor', 'none', ...
    'Color', [0.78 0.16 0.04], ...
    'FontSize', 12, ...
    'FontWeight', 'bold', ...
    'HorizontalAlignment', 'left', ...
    'VerticalAlignment', 'middle');
timeBox = annotation(fig, 'textbox', [0.66 0.915 0.30 0.055], ...
    'String', 'Time: 0.0 s | 1x real time', ...
    'EdgeColor', 'none', ...
    'Color', [0.12 0.12 0.12], ...
    'FontSize', 11, ...
    'FontWeight', 'bold', ...
    'HorizontalAlignment', 'right', ...
    'VerticalAlignment', 'middle');

desiredLine = plot3(ax, desiredPosition(:, 1), desiredPosition(:, 2), desiredPosition(:, 3), '--', ...
    'Color', [0.35, 0.45, 0.90], 'LineWidth', 1.4, 'DisplayName', 'Reference trajectory');
referenceHandles = fc_render_reference_markers(ax, scenario, struct('ZOffset', 0.03));
localSetReferenceMarkerLabels(referenceHandles);

takeoffLandingPoint = localTakeoffLandingPoint(result, scenario);
takeoffLandingMarker = scatter3(ax, takeoffLandingPoint(1), takeoffLandingPoint(2), takeoffLandingPoint(3) + 0.06, ...
    120, [0.86 0.08 0.10], 'filled', 'Marker', 'p', ...
    'MarkerEdgeColor', [0.15 0.02 0.02], 'LineWidth', 1.0, ...
    'DisplayName', 'Takeoff and landing point');
text(ax, takeoffLandingPoint(1) - 0.75, takeoffLandingPoint(2) - 0.55, takeoffLandingPoint(3) + 0.75, ...
    'Takeoff and landing point', 'Color', [0.55 0.04 0.04], ...
    'FontWeight', 'bold', 'FontSize', 9, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1], 'Margin', 2);

payloadTrail = plot3(ax, nan, nan, nan, 'Color', [0.1, 0.55, 0.2], 'LineWidth', 2.0, ...
    'DisplayName', 'Display screen historical trajectory');
payloadRecentTrail = plot3(ax, nan, nan, nan, 'Color', [0.1, 0.75, 0.95], ...
    'LineWidth', 2.3, 'HandleVisibility', 'off');
payloadPoint = scatter3(ax, nan, nan, nan, 100, 'filled', ...
    'MarkerFaceColor', [0.85, 0.2, 0.15], 'HandleVisibility', 'off');
targetPoint = scatter3(ax, nan, nan, nan, 140, 'filled', ...
    'MarkerFaceColor', [0.95, 0.80, 0.10], ...
    'MarkerEdgeColor', [0.12, 0.10, 0.02], 'Marker', 'diamond', ...
    'HandleVisibility', 'off');
headingArrow = quiver3(ax, nan, nan, nan, nan, nan, nan, 0, ...
    'Color', [0.65, 0.08, 0.08], 'LineWidth', 2.2, ...
    'MaxHeadSize', 0.8, 'HandleVisibility', 'off');
vehicleScatter = scatter3(ax, nan(size(uavPositions, 2), 1), ...
    nan(size(uavPositions, 2), 1), nan(size(uavPositions, 2), 1), ...
    80, 'filled', 'MarkerFaceColor', [0.12, 0.32, 0.75], ...
    'HandleVisibility', 'off');

uavTrails = gobjects(size(uavPositions, 2), 1);
uavRecentTrails = gobjects(size(uavPositions, 2), 1);
uavLabelHandles = gobjects(size(uavPositions, 2), 1);
for uavIndex = 1:size(uavPositions, 2)
    uavTrails(uavIndex) = plot3(ax, nan, nan, nan, '-', ...
        'Color', localUavTrailColor(uavIndex), 'LineWidth', 0.9, ...
        'DisplayName', sprintf('UAV%d historical trajectory', uavIndex));
    uavRecentTrails(uavIndex) = plot3(ax, nan, nan, nan, '-', ...
        'Color', localUavTrailColor(uavIndex), 'LineWidth', 1.8, ...
        'HandleVisibility', 'off');
    uavLabelHandles(uavIndex) = text(ax, nan, nan, nan, sprintf('UAV%d', uavIndex), ...
        'Color', localUavTrailColor(uavIndex), 'FontWeight', 'bold', 'FontSize', 10, ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');
end
payloadLabelHandle = text(ax, nan, nan, nan, 'Rigid display screen', ...
    'Color', [0.08 0.40 0.12], 'FontWeight', 'bold', 'FontSize', 10, ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
    'BackgroundColor', [1 1 1], 'Margin', 2);

legendHandles = [desiredLine; payloadTrail; uavTrails(:); takeoffLandingMarker];
legend(ax, legendHandles(isgraphics(legendHandles)), 'Location', 'northeastoutside', 'AutoUpdate', 'off');
localAddScaleBarAndAxesCue(ax, xlimValues, ylimValues, zlimValues);
[~, topViewHandles] = localCreateTopViewInset(fig, result, desiredPosition, uavPositions, xlimValues, ylimValues);

vehicleModelHandles = gobjects(0);
cableCurveHandles = gobjects(0);
payloadRigidHandles = {};
if isfield(result, 'sceneObstacles') && ~isempty(result.sceneObstacles)
    fc_render_scene_obstacles(ax, result.sceneObstacles);
end

frameIndices = unique(round(linspace(1, numel(result.time), localAnimationMaxFrames(scenario, numel(result.time)))));
[animationDelayS, playbackSpeedMultiplier] = localAnimationTiming(result, scenario, frameIndices);
metadata = localAnimationMetadata(result, scenario, frameIndices, animationDelayS, playbackSpeedMultiplier, titleText);

for frameIdx = 1:numel(frameIndices)
    index = frameIndices(frameIdx);
    payload = result.payloadPosition(index, :);
    payloadEuler = localPayloadEuler(result, index);
    currentTarget = desiredPosition(index, :);
    vehicles = squeeze(uavPositions(index, :, :));
    if size(vehicles, 1) == 1
        vehicles = reshape(vehicles, 1, 3);
    end
    vehicleEuler = localVehicleEuler(result, index, size(vehicles, 1));

    set(payloadTrail, 'XData', result.payloadPosition(1:index, 1), ...
        'YData', result.payloadPosition(1:index, 2), ...
        'ZData', result.payloadPosition(1:index, 3));
    recentIndices = fc_recent_trail_indices(result.time, index, localRecentTrailDuration(result, scenario));
    set(payloadRecentTrail, 'XData', result.payloadPosition(recentIndices, 1), ...
        'YData', result.payloadPosition(recentIndices, 2), ...
        'ZData', result.payloadPosition(recentIndices, 3));
    set(payloadPoint, 'XData', payload(1), 'YData', payload(2), 'ZData', payload(3));
    set(targetPoint, 'XData', currentTarget(1), 'YData', currentTarget(2), 'ZData', currentTarget(3));
    headingVector = localPayloadDisplayDirection(payloadEuler(3), 0.7);
    set(headingArrow, 'XData', payload(1), 'YData', payload(2), 'ZData', payload(3) + 0.18, ...
        'UData', headingVector(1), 'VData', headingVector(2), 'WData', headingVector(3));
    phaseLabel = localMissionPhaseLabel(result, index);
    set(phaseBox, 'String', sprintf('Phase: %s', phaseLabel));
    set(timeBox, 'String', sprintf('Time: %.1f s | %dx real time', ...
        result.time(index), playbackSpeedMultiplier));
    localUpdateTopViewInset(topViewHandles, result, index, vehicles);
    if localPayloadIsRigidPanel(scenario)
        set(payloadPoint, 'Visible', 'off');
        localDeleteGraphics(payloadRigidHandles);
        payloadRigidHandles = localRenderPayloadRigidPanel(ax, payload, payloadEuler, scenario);
    else
        set(payloadPoint, 'Visible', 'on');
    end
    set(payloadLabelHandle, 'Position', payload + [0 0 0.92], 'String', 'Rigid display screen');
    set(vehicleScatter, 'XData', vehicles(:, 1), 'YData', vehicles(:, 2), 'ZData', vehicles(:, 3));

    localDeleteGraphics(vehicleModelHandles);
    localDeleteGraphics(cableCurveHandles);
    vehicleModelHandles = gobjects(0);
    cableCurveHandles = gobjects(0);
    payloadAttachmentPoints = localPayloadAttachmentPoints(scenario, payload, payloadEuler);
    for k = 1:size(vehicles, 1)
        set(uavTrails(k), 'XData', squeeze(uavPositions(1:index, k, 1)), ...
            'YData', squeeze(uavPositions(1:index, k, 2)), ...
            'ZData', squeeze(uavPositions(1:index, k, 3)));
        set(uavRecentTrails(k), 'XData', squeeze(uavPositions(recentIndices, k, 1)), ...
            'YData', squeeze(uavPositions(recentIndices, k, 2)), ...
            'ZData', squeeze(uavPositions(recentIndices, k, 3)));
        set(uavLabelHandles(k), 'Position', vehicles(k, :) + [0 0 0.18], ...
            'String', sprintf('UAV%d', k));
        thrustRatio = 0.0;
        if isfield(result, 'vehicleThrustRatio') && ~isempty(result.vehicleThrustRatio)
            thrustRatio = result.vehicleThrustRatio(index, k);
        end
        tensionRatio = localTensionRatio(result, scenario, index, k);
        cableCurveHandles = [cableCurveHandles; fc_render_cable_curve(ax, payloadAttachmentPoints(k, :), vehicles(k, :), tensionRatio, ...
            struct('samples', 24, 'CableLengthM', scenario.cables.length_m))]; %#ok<AGROW>
        vehicleModelHandles = [vehicleModelHandles; fc_render_vehicle_model(ax, vehicles(k, :), vehicleEuler(k, :), localUavVisualScale(scenario), thrustRatio)]; %#ok<AGROW>
    end

    drawnow;
    frame = getframe(fig);
    [imageData, colorMap] = rgb2ind(frame2im(frame), 256);
    if frameIdx == 1
        imwrite(imageData, colorMap, outputPath, 'gif', 'LoopCount', inf, 'DelayTime', animationDelayS);
    else
        imwrite(imageData, colorMap, outputPath, 'gif', 'WriteMode', 'append', 'DelayTime', animationDelayS);
    end
end

close(fig);
end

function localAddScaleBarAndAxesCue(ax, xlimValues, ylimValues, zlimValues)
rangeX = max(diff(xlimValues), eps);
rangeY = max(diff(ylimValues), eps);
rangeZ = max(diff(zlimValues), eps);
origin = [xlimValues(1) + 0.10 * rangeX, ylimValues(1) + 0.10 * rangeY, zlimValues(1) + 0.05 * rangeZ];
scaleLength = 1.0;
plot3(ax, origin(1) + [0 scaleLength], origin(2) + [0 0], origin(3) + [0 0], ...
    'Color', [0.08 0.08 0.08], 'LineWidth', 2.2, 'HandleVisibility', 'off');
text(ax, origin(1) + 0.5 * scaleLength, origin(2), origin(3) + 0.06 * rangeZ, '1 m', ...
    'Color', [0.08 0.08 0.08], 'FontSize', 8, 'FontWeight', 'bold', ...
    'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1], 'Margin', 1, ...
    'HandleVisibility', 'off');

cueOrigin = [xlimValues(2) - 0.18 * rangeX, ylimValues(1) + 0.12 * rangeY, zlimValues(1) + 0.10 * rangeZ];
cueLength = 0.28 * min(rangeX, rangeY);
quiver3(ax, cueOrigin(1), cueOrigin(2), cueOrigin(3), cueLength, 0, 0, 0, ...
    'Color', [0.24 0.24 0.24], 'LineWidth', 1.2, 'MaxHeadSize', 0.8, 'HandleVisibility', 'off');
quiver3(ax, cueOrigin(1), cueOrigin(2), cueOrigin(3), 0, cueLength, 0, 0, ...
    'Color', [0.24 0.24 0.24], 'LineWidth', 1.2, 'MaxHeadSize', 0.8, 'HandleVisibility', 'off');
quiver3(ax, cueOrigin(1), cueOrigin(2), cueOrigin(3), 0, 0, 0.18 * rangeZ, 0, ...
    'Color', [0.24 0.24 0.24], 'LineWidth', 1.2, 'MaxHeadSize', 0.8, 'HandleVisibility', 'off');
text(ax, cueOrigin(1) + cueLength, cueOrigin(2), cueOrigin(3), 'X', ...
    'Color', [0.24 0.24 0.24], 'FontSize', 8, 'FontWeight', 'bold', 'HandleVisibility', 'off');
text(ax, cueOrigin(1), cueOrigin(2) + cueLength, cueOrigin(3), 'Y', ...
    'Color', [0.24 0.24 0.24], 'FontSize', 8, 'FontWeight', 'bold', 'HandleVisibility', 'off');
text(ax, cueOrigin(1), cueOrigin(2), cueOrigin(3) + 0.18 * rangeZ, 'Z', ...
    'Color', [0.24 0.24 0.24], 'FontSize', 8, 'FontWeight', 'bold', 'HandleVisibility', 'off');
end

function [insetAx, handles] = localCreateTopViewInset(fig, result, desiredPosition, uavPositions, xlimValues, ylimValues)
insetAx = axes(fig, 'Position', [0.705 0.560 0.205 0.205], 'Color', [1 1 1], ...
    'Box', 'on', 'LineWidth', 0.7, 'FontSize', 7);
hold(insetAx, 'on');
axis(insetAx, 'equal');
xlim(insetAx, xlimValues);
ylim(insetAx, ylimValues);
plot(insetAx, desiredPosition(:, 1), desiredPosition(:, 2), '--', ...
    'Color', [0.35, 0.45, 0.90], 'LineWidth', 0.9);
plot(insetAx, result.payloadPosition(:, 1), result.payloadPosition(:, 2), '-', ...
    'Color', [0.80 0.86 0.80], 'LineWidth', 0.8);
handles.payloadTrail = plot(insetAx, nan, nan, '-', ...
    'Color', [0.10 0.55 0.20], 'LineWidth', 1.3);
handles.payloadPoint = scatter(insetAx, nan, nan, 22, [0.85 0.20 0.15], 'filled');
handles.uavPoints = scatter(insetAx, nan(size(uavPositions, 2), 1), nan(size(uavPositions, 2), 1), ...
    18, localInsetUavColors(size(uavPositions, 2)), 'filled', 'MarkerEdgeColor', [0.15 0.15 0.15]);
title(insetAx, 'Top view', 'FontWeight', 'bold', 'FontSize', 7);
xlabel(insetAx, 'X (m)', 'FontSize', 7);
ylabel(insetAx, 'Y (m)', 'FontSize', 7);
grid(insetAx, 'on');
end

function localUpdateTopViewInset(handles, result, index, vehicles)
if ~isstruct(handles)
    return;
end
set(handles.payloadTrail, 'XData', result.payloadPosition(1:index, 1), ...
    'YData', result.payloadPosition(1:index, 2));
set(handles.payloadPoint, 'XData', result.payloadPosition(index, 1), ...
    'YData', result.payloadPosition(index, 2));
set(handles.uavPoints, 'XData', vehicles(:, 1), 'YData', vehicles(:, 2));
end

function colors = localInsetUavColors(count)
colors = zeros(count, 3);
for index = 1:count
    colors(index, :) = localUavTrailColor(index);
end
end

function frameCount = localAnimationMaxFrames(scenario, sampleCount)
frameCount = min(120, sampleCount);
if isfield(scenario, 'outputs') && isfield(scenario.outputs, 'animation_max_frames')
    configured = round(double(scenario.outputs.animation_max_frames));
    if isfinite(configured) && configured > 0
        frameCount = min(configured, sampleCount);
    end
end
frameCount = max(1, frameCount);
end

function [delayS, speedMultiplier] = localAnimationTiming(result, scenario, frameIndices)
targetDelayS = localAnimationDelayS(scenario);
delayS = targetDelayS;
speedMultiplier = 1;
if numel(frameIndices) < 2
    return;
end
frameTimes = result.time(frameIndices);
physicalStepS = median(diff(frameTimes));
if ~isfinite(physicalStepS) || physicalStepS <= 0
    return;
end
speedMultiplier = max(1, round(physicalStepS / targetDelayS));
delayS = max(0.01, physicalStepS / speedMultiplier);
speedMultiplier = max(1, round(physicalStepS / delayS));
end

function delayS = localAnimationDelayS(scenario)
delayS = 0.06;
if isfield(scenario, 'outputs') && isfield(scenario.outputs, 'animation_delay_s')
    configured = double(scenario.outputs.animation_delay_s);
    if isfinite(configured) && configured > 0
        delayS = configured;
    end
end
delayS = max(0.01, delayS);
end

function metadata = localAnimationMetadata(result, scenario, frameIndices, delayS, speedMultiplier, titleText)
phaseLabels = strings(1, numel(frameIndices));
for index = 1:numel(frameIndices)
    phaseLabels(index) = localMissionPhaseLabel(result, frameIndices(index));
end
metadata = struct();
metadata.language = "en";
metadata.title = string(titleText);
metadata.frame_delay_s = delayS;
metadata.playback_speed_multiplier = speedMultiplier;
metadata.phase_labels = unique(phaseLabels, 'stable');
metadata.uav_labels = "UAV" + string(1:scenario.vehicle.count);
metadata.payload_label = "Rigid display screen";
metadata.time_label_format = "Time: %.1f s | %dx real time";
metadata.scale_bar_label = "1 m";
metadata.inset_label = "Top view";
end

function localDeleteGraphics(graphicsValue)
if iscell(graphicsValue)
    for index = 1:numel(graphicsValue)
        localDeleteGraphics(graphicsValue{index});
    end
    return;
end
if isempty(graphicsValue)
    return;
end
delete(graphicsValue(isgraphics(graphicsValue)));
end

function localSetReferenceMarkerLabels(handles)
if ~isstruct(handles)
    return;
end
if isfield(handles, 'path') && isgraphics(handles.path)
    set(handles.path, 'DisplayName', 'Waypoint connection line', 'HandleVisibility', 'off');
end
if isfield(handles, 'waypoints') && isgraphics(handles.waypoints)
    set(handles.waypoints, 'DisplayName', 'Waypoints', 'HandleVisibility', 'off');
end
if isfield(handles, 'goal') && isgraphics(handles.goal)
    set(handles.goal, 'DisplayName', 'Final target point', 'HandleVisibility', 'off');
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

function ratio = localTensionRatio(result, scenario, index, uavIndex)
ratio = 0.7;
if isfield(result, 'tensions') && ~isempty(result.tensions)
    minTension = scenario.cables.min_tension_n;
    maxTension = scenario.cables.max_tension_n;
    ratio = (result.tensions(index, uavIndex) - minTension) / max(maxTension - minTension, eps);
end
ratio = max(0, min(1, ratio));
end

function tf = localPayloadIsRigidPanel(scenario)
tf = isfield(scenario, 'payload') && isfield(scenario.payload, 'shape') && ...
    any(strcmp(char(string(scenario.payload.shape)), {'box', 'screen_panel'}));
end

function handles = localRenderPayloadRigidPanel(ax, payload, payloadEuler, scenario)
shape = char(string(scenario.payload.shape));
if strcmp(shape, 'screen_panel')
    handles = fc_render_payload_screen(ax, payload, payloadEuler, scenario, ...
        struct('ShowLabels', false, 'ShowCenterOfMass', true));
else
    handles = fc_render_payload_box(ax, payload, payloadEuler, scenario, ...
        struct('ShowLabels', false, 'ShowCenterOfMass', true));
end
end

function points = localPayloadAttachmentPoints(scenario, payloadPoint, payloadEuler)
if nargin < 3 || isempty(payloadEuler)
    payloadEuler = [0 0 0];
end
attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end
centerOfMassBody = [0 0 0];
if isfield(scenario.payload, 'center_of_mass_body_m')
    centerOfMassBody = reshape(scenario.payload.center_of_mass_body_m, 1, []);
end
rotation = localRotationMatrix(payloadEuler);
points = zeros(size(attachPoints));
for index = 1:size(attachPoints, 1)
    points(index, :) = reshape(payloadPoint, 1, []) + (rotation * (attachPoints(index, :) - centerOfMassBody)')';
end
end

function payloadEuler = localPayloadEuler(result, index)
if isfield(result, 'payloadEulerRad') && ~isempty(result.payloadEulerRad)
    payloadEuler = result.payloadEulerRad(index, :);
else
    payloadEuler = [0 0 0];
end
end

function vehicleEuler = localVehicleEuler(result, index, vehicleCount)
if isfield(result, 'uavEulerRad') && ~isempty(result.uavEulerRad)
    vehicleEuler = squeeze(result.uavEulerRad(index, :, :));
elseif isfield(result, 'vehicleEulerRad') && ~isempty(result.vehicleEulerRad)
    vehicleEuler = squeeze(result.vehicleEulerRad(index, :, :));
else
    vehicleEuler = zeros(vehicleCount, 3);
end
if size(vehicleEuler, 1) == 1
    vehicleEuler = reshape(vehicleEuler, 1, 3);
end
end

function label = localMissionPhaseLabel(result, index)
phase = "transport";
if isfield(result, 'missionPhase') && ~isempty(result.missionPhase)
    phase = string(result.missionPhase(index));
end
switch phase
    case "lift_to_A"
        label = "Lift display screen to waypoint A";
    case "hover_A_initial"
        label = "Initial hover at waypoint A";
    case "translate_A_to_B_fore_aft"
        label = "Straight translation from waypoint A to waypoint B";
    case "hover_B"
        label = "Hover at waypoint B";
    case "spin_left_90_at_B"
        label = "Left 90-degree yaw rotation at waypoint B";
    case "translate_B_to_C"
        label = "Straight translation from waypoint B to waypoint C";
    case "hover_C"
        label = "Hover at waypoint C";
    case "translate_C_to_D"
        label = "Straight translation from waypoint C to waypoint D";
    case "hover_D"
        label = "Hover at waypoint D";
    case "arc_D_to_Dprime_left_90"
        label = "Left 90-degree turn from waypoint D to waypoint D prime";
    case "hover_Dprime"
        label = "Hover at waypoint D prime";
    case "translate_Dprime_to_A"
        label = "Return translation from waypoint D prime to waypoint A";
    case "hover_A_final"
        label = "Final hover at waypoint A";
    case "place_payload_to_O"
        label = "Lower display screen to the landing point";
    case "uav_land"
        label = "UAV landing after payload placement";
    case "complete"
        label = "Mission complete";
    otherwise
        label = string(regexprep(char(phase), '_+', ' '));
end
end

function point = localTakeoffLandingPoint(result, scenario)
waypoints = localReferenceWaypoints(scenario);
if ~isempty(waypoints)
    point = waypoints(1, :);
else
    point = result.payloadPosition(1, :);
end
end

function direction = localPayloadDisplayDirection(yaw, lengthValue)
direction = lengthValue .* [-sin(yaw), cos(yaw), 0];
end

function desiredPosition = localDesiredPosition(result)
if isfield(result, 'desiredPosition') && ~isempty(result.desiredPosition)
    desiredPosition = result.desiredPosition;
else
    desiredPosition = result.referencePosition;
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

function duration = localRecentTrailDuration(result, scenario)
duration = 2.0;
if isfield(result, 'recentTrailDurationS') && ~isempty(result.recentTrailDurationS)
    duration = result.recentTrailDurationS;
elseif isfield(scenario, 'outputs') && isfield(scenario.outputs, 'recent_trail_duration_s')
    duration = scenario.outputs.recent_trail_duration_s;
end
duration = max(0, duration);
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

function rotation = localRotationMatrix(euler)
roll = euler(1);
pitch = euler(2);
yaw = euler(3);
cr = cos(roll); sr = sin(roll);
cp = cos(pitch); sp = sin(pitch);
cy = cos(yaw); sy = sin(yaw);
rotation = [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr
    -sp, cp * sr, cp * cr
];
end

function scale = localUavVisualScale(scenario)
scale = fc_uav_visual_scale(scenario);
end
