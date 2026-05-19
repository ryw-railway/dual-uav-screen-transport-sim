function handles = fc_render_payload_box(ax, payloadPosition, payloadEulerRad, scenario, options)
%FC_RENDER_PAYLOAD_BOX Render a rigid box payload and its attachment points.

handles = {};
if isempty(ax) || ~isvalid(ax)
    return;
end
if nargin < 5 || isempty(options)
    options = struct();
end

wasHolding = ishold(ax);
hold(ax, 'on');
cleanup = onCleanup(@() localRestoreHold(ax, wasHolding));

payloadPosition = reshape(payloadPosition, 1, []);
payloadEulerRad = reshape(payloadEulerRad, 1, []);
attachPoints = localAttachPoints(scenario);
geometry = localPayloadGeometry(scenario, attachPoints);
rotation = localRotationMatrix(payloadEulerRad);
centerOfMassBody = localCenterOfMassBody(scenario);

half = geometry.size_m ./ 2;
verticesLocal = [
    -half(1) -half(2) -half(3)
    half(1) -half(2) -half(3)
    half(1) half(2) -half(3)
    -half(1) half(2) -half(3)
    -half(1) -half(2) half(3)
    half(1) -half(2) half(3)
    half(1) half(2) half(3)
    -half(1) half(2) half(3)
];
faces = [
    1 2 3 4
    5 6 7 8
    1 2 6 5
    2 3 7 6
    3 4 8 7
    4 1 5 8
];

verticesWorld = localTransform(verticesLocal + geometry.center_body_m - centerOfMassBody, rotation, payloadPosition);
attachmentWorld = localTransform(attachPoints - centerOfMassBody, rotation, payloadPosition);

bodyHandle = patch( ...
    'Parent', ax, ...
    'Vertices', verticesWorld, ...
    'Faces', faces, ...
    'FaceColor', localField(options, 'FaceColor', [0.86 0.48 0.18]), ...
    'FaceAlpha', localField(options, 'FaceAlpha', 0.28), ...
    'EdgeColor', localField(options, 'EdgeColor', [0.35 0.18 0.08]), ...
    'LineWidth', 1.0);
markerHandle = scatter3(ax, attachmentWorld(:, 1), attachmentWorld(:, 2), attachmentWorld(:, 3), ...
    36, 'filled', 'MarkerFaceColor', [0.95 0.78 0.22], 'MarkerEdgeColor', [0.2 0.12 0.02]);
handles = {bodyHandle, markerHandle};

if localField(options, 'ShowCenterOfMass', true)
    centerHandle = scatter3(ax, payloadPosition(1), payloadPosition(2), payloadPosition(3), ...
        46, 'filled', 'Marker', 'o', 'MarkerFaceColor', [0.05 0.12 0.22], ...
        'MarkerEdgeColor', [1.0 1.0 1.0], 'LineWidth', 0.8);
    handles{end + 1} = centerHandle;
    if localField(options, 'ShowCenterOfMassLabel', true)
        labelHandle = text(ax, payloadPosition(1), payloadPosition(2), payloadPosition(3), ...
            '  质心', 'FontSize', 8, 'Color', [0.05 0.12 0.22], 'FontWeight', 'bold');
        handles{end + 1} = labelHandle;
    end
end

if localField(options, 'ShowLabels', true)
    for index = 1:size(attachmentWorld, 1)
        labelHandle = text(ax, attachmentWorld(index, 1), attachmentWorld(index, 2), attachmentWorld(index, 3), ...
            sprintf('  %d', index), 'FontSize', 8, 'Color', [0.15 0.1 0.02], 'FontWeight', 'bold');
        handles{end + 1} = labelHandle; %#ok<AGROW>
    end
end
end

function localRestoreHold(ax, wasHolding)
if isvalid(ax) && ~wasHolding
    hold(ax, 'off');
end
end

function points = localTransform(localPoints, rotation, position)
points = (rotation * localPoints')' + position;
end

function attachPoints = localAttachPoints(scenario)
attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end
end

function geometry = localPayloadGeometry(scenario, attachPoints)
geometry = struct();
geometry.center_body_m = [0 0 0];
if isfield(scenario.payload, 'size_m')
    geometry.size_m = reshape(scenario.payload.size_m, 1, []);
    return;
end

spanXY = max(attachPoints(:, 1:2), [], 1) - min(attachPoints(:, 1:2), [], 1);
sizeXY = max(spanXY + [0.25 0.25], [0.7 0.5]);
height = max(0.28, 0.22 * max(sizeXY));
topZ = max(attachPoints(:, 3));
geometry.size_m = [sizeXY, height];
geometry.center_body_m = [
    mean([min(attachPoints(:, 1)), max(attachPoints(:, 1))]), ...
    mean([min(attachPoints(:, 2)), max(attachPoints(:, 2))]), ...
    topZ - height / 2
];
end

function centerOfMassBody = localCenterOfMassBody(scenario)
centerOfMassBody = [0 0 0];
if isfield(scenario.payload, 'center_of_mass_body_m')
    centerOfMassBody = reshape(scenario.payload.center_of_mass_body_m, 1, []);
end
end

function value = localField(options, fieldName, defaultValue)
value = defaultValue;
if isfield(options, fieldName) && ~isempty(options.(fieldName))
    value = options.(fieldName);
end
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
