function fc_export_animation(result, scenario, outputPath)
%FC_EXPORT_ANIMATION Export a GIF animation of the cooperative transport trajectory.

uavPositions = localUavPositions(result, scenario);
allVehiclePoints = reshape(uavPositions, [], 3);

desiredPosition = localDesiredPosition(result);
allPoints = [result.payloadPosition; desiredPosition; allVehiclePoints; 0 0 0];
mins = min(allPoints, [], 1);
maxs = max(allPoints, [], 1);
ranges = maxs - mins;
margin = max(ranges * 0.08, [1 1 1]);

xlimValues = [mins(1) - margin(1), maxs(1) + margin(1)];
ylimValues = [mins(2) - margin(2), maxs(2) + margin(2)];
zlimValues = [min(0, mins(3) - margin(3) * 0.2), maxs(3) + margin(3)];

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 960, 720]);
ax = axes(fig);
hold(ax, 'on');
grid(ax, 'on');
view(ax, 35, 24);
axis(ax, 'equal');
xlabel(ax, 'X (m)');
ylabel(ax, 'Y (m)');
zlabel(ax, 'Z (m)');
title(ax, '四机协同吊运动画');
xlim(ax, xlimValues);
ylim(ax, ylimValues);
zlim(ax, zlimValues);

plot3(ax, desiredPosition(:, 1), desiredPosition(:, 2), desiredPosition(:, 3), '--', ...
    'Color', [0.7, 0.75, 0.95], 'LineWidth', 1.0);
payloadTrail = plot3(ax, nan, nan, nan, 'Color', [0.1, 0.55, 0.2], 'LineWidth', 2.0);
payloadRecentTrail = plot3(ax, nan, nan, nan, 'Color', [0.1, 0.75, 0.95], 'LineWidth', 2.3);
payloadPoint = scatter3(ax, nan, nan, nan, 100, 'filled', 'MarkerFaceColor', [0.85, 0.2, 0.15]);
vehicleScatter = scatter3(ax, nan(size(uavPositions, 2), 1), nan(size(uavPositions, 2), 1), nan(size(uavPositions, 2), 1), 80, 'filled', 'MarkerFaceColor', [0.12, 0.32, 0.75]);
uavTrails = gobjects(size(uavPositions, 2), 1);
uavRecentTrails = gobjects(size(uavPositions, 2), 1);
for uavIndex = 1:size(uavPositions, 2)
    uavTrails(uavIndex) = plot3(ax, nan, nan, nan, '-', ...
        'Color', localUavTrailColor(uavIndex), 'LineWidth', 0.9);
    uavRecentTrails(uavIndex) = plot3(ax, nan, nan, nan, '-', ...
        'Color', localUavTrailColor(uavIndex), 'LineWidth', 1.8);
end
vehicleModelHandles = gobjects(0);
cableCurveHandles = gobjects(0);
payloadBoxHandles = {};
if isfield(result, 'sceneObstacles') && ~isempty(result.sceneObstacles)
    fc_render_scene_obstacles(ax, result.sceneObstacles);
end

frameIndices = unique(round(linspace(1, numel(result.time), min(120, numel(result.time)))));
for frameIdx = 1:numel(frameIndices)
    index = frameIndices(frameIdx);
    payload = result.payloadPosition(index, :);
    payloadEuler = localPayloadEuler(result, index);
    vehicles = squeeze(uavPositions(index, :, :));
    if size(vehicles, 1) == 1
        vehicles = reshape(vehicles, 1, 3);
    end
    if isfield(result, 'uavEulerRad') && ~isempty(result.uavEulerRad)
        vehicleEuler = squeeze(result.uavEulerRad(index, :, :));
    elseif isfield(result, 'vehicleEulerRad') && ~isempty(result.vehicleEulerRad)
        vehicleEuler = squeeze(result.vehicleEulerRad(index, :, :));
    else
        vehicleEuler = zeros(size(vehicles));
    end

    set(payloadTrail, 'XData', result.payloadPosition(1:index, 1), ...
        'YData', result.payloadPosition(1:index, 2), ...
        'ZData', result.payloadPosition(1:index, 3));
    recentIndices = fc_recent_trail_indices(result.time, index, localRecentTrailDuration(result, scenario));
    set(payloadRecentTrail, 'XData', result.payloadPosition(recentIndices, 1), ...
        'YData', result.payloadPosition(recentIndices, 2), ...
        'ZData', result.payloadPosition(recentIndices, 3));
    set(payloadPoint, 'XData', payload(1), 'YData', payload(2), 'ZData', payload(3));
    if localPayloadIsBox(scenario)
        set(payloadPoint, 'Visible', 'off');
        localDeleteGraphics(payloadBoxHandles);
        payloadBoxHandles = fc_render_payload_box(ax, payload, payloadEuler, scenario, struct('ShowLabels', false, 'ShowCenterOfMass', true));
    else
        set(payloadPoint, 'Visible', 'on');
    end
    set(vehicleScatter, 'XData', vehicles(:, 1), 'YData', vehicles(:, 2), 'ZData', vehicles(:, 3));
    if ~isempty(vehicleModelHandles)
        delete(vehicleModelHandles(isgraphics(vehicleModelHandles)));
    end
    if ~isempty(cableCurveHandles)
        delete(cableCurveHandles(isgraphics(cableCurveHandles)));
    end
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
        imwrite(imageData, colorMap, outputPath, 'gif', 'LoopCount', inf, 'DelayTime', 0.06);
    else
        imwrite(imageData, colorMap, outputPath, 'gif', 'WriteMode', 'append', 'DelayTime', 0.06);
    end
end

close(fig);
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

function tf = localPayloadIsBox(scenario)
tf = isfield(scenario, 'payload') && isfield(scenario.payload, 'shape') && ...
    strcmp(char(string(scenario.payload.shape)), 'box');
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

function desiredPosition = localDesiredPosition(result)
if isfield(result, 'desiredPosition') && ~isempty(result.desiredPosition)
    desiredPosition = result.desiredPosition;
else
    desiredPosition = result.referencePosition;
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
