function handles = fc_render_vehicle_model(ax, position, euler, scale, thrustRatio)
%FC_RENDER_VEHICLE_MODEL Draw a lightweight quadrotor model on axes.

if nargin < 4 || isempty(scale)
    scale = 0.6;
end
if nargin < 5 || isempty(thrustRatio)
    thrustRatio = 0.0;
end

handles = gobjects(0);
if isempty(ax) || ~isvalid(ax)
    return;
end

wasHolding = ishold(ax);
hold(ax, 'on');
cleanup = onCleanup(@() localRestoreHold(ax, wasHolding));

position = reshape(position, 1, []);
rotation = localRotationMatrix(reshape(euler, 1, []));
armX = scale .* [-1 0 0; 1 0 0];
armY = scale .* [0 -1 0; 0 1 0];
rotors = scale .* [1 0 0; -1 0 0; 0 1 0; 0 -1 0];
body = scale .* [
    0.22 0.12 0
    -0.16 0.12 0
    -0.20 0 0
    -0.16 -0.12 0
    0.22 -0.12 0
    0.30 0 0
    0.22 0.12 0
];
nose = scale .* [0 0 0; 0.42 0 0];

armXWorld = localTransform(armX, rotation, position);
armYWorld = localTransform(armY, rotation, position);
rotorWorld = localTransform(rotors, rotation, position);
bodyWorld = localTransform(body, rotation, position);
noseWorld = localTransform(nose, rotation, position);

color = localThrustColor(thrustRatio);
handles(end + 1) = plot3(ax, armXWorld(:, 1), armXWorld(:, 2), armXWorld(:, 3), '-', 'Color', [0.08 0.08 0.08], 'LineWidth', 2.0, 'HandleVisibility', 'off');
handles(end + 1) = plot3(ax, armYWorld(:, 1), armYWorld(:, 2), armYWorld(:, 3), '-', 'Color', [0.08 0.08 0.08], 'LineWidth', 2.0, 'HandleVisibility', 'off');
handles(end + 1) = fill3(ax, bodyWorld(:, 1), bodyWorld(:, 2), bodyWorld(:, 3), [0.12 0.18 0.25], ...
    'FaceAlpha', 0.88, 'EdgeColor', [0.02 0.03 0.05], 'LineWidth', 0.8, 'HandleVisibility', 'off');
handles(end + 1) = plot3(ax, noseWorld(:, 1), noseWorld(:, 2), noseWorld(:, 3), '-', 'Color', [0.95 0.85 0.2], 'LineWidth', 1.6, 'HandleVisibility', 'off');
handles(end + 1) = scatter3(ax, position(1), position(2), position(3), 32, 'filled', 'MarkerFaceColor', [0.15 0.22 0.32], 'HandleVisibility', 'off');

theta = linspace(0, 2 * pi, 24);
circleLocal = scale * 0.18 .* [cos(theta(:)), sin(theta(:)), zeros(numel(theta), 1)];
for idx = 1:size(rotorWorld, 1)
    circleWorld = localTransform(circleLocal + rotors(idx, :), rotation, position);
    handles(end + 1) = fill3(ax, circleWorld(:, 1), circleWorld(:, 2), circleWorld(:, 3), color, ...
        'FaceAlpha', 0.14 + 0.18 * min(1, thrustRatio), 'EdgeColor', 'none', 'HandleVisibility', 'off'); %#ok<AGROW>
    handles(end + 1) = plot3(ax, circleWorld(:, 1), circleWorld(:, 2), circleWorld(:, 3), '-', 'Color', color, 'LineWidth', 1.2, 'HandleVisibility', 'off'); %#ok<AGROW>
    handles(end + 1) = scatter3(ax, rotorWorld(idx, 1), rotorWorld(idx, 2), rotorWorld(idx, 3), 24, ...
        'filled', 'MarkerFaceColor', [0.04 0.04 0.04], 'MarkerEdgeColor', [0.8 0.8 0.8], 'HandleVisibility', 'off'); %#ok<AGROW>
end

axisLocal = scale * 0.45 .* [0 0 0; 1 0 0; 0 0 0; 0 1 0; 0 0 0; 0 0 1];
axisWorld = localTransform(axisLocal, rotation, position);
handles(end + 1) = plot3(ax, axisWorld(1:2, 1), axisWorld(1:2, 2), axisWorld(1:2, 3), '-', 'Color', [0.85 0.15 0.15], 'LineWidth', 1.0, 'HandleVisibility', 'off');
handles(end + 1) = plot3(ax, axisWorld(3:4, 1), axisWorld(3:4, 2), axisWorld(3:4, 3), '-', 'Color', [0.15 0.65 0.2], 'LineWidth', 1.0, 'HandleVisibility', 'off');
handles(end + 1) = plot3(ax, axisWorld(5:6, 1), axisWorld(5:6, 2), axisWorld(5:6, 3), '-', 'Color', [0.15 0.25 0.85], 'LineWidth', 1.0, 'HandleVisibility', 'off');
end

function localRestoreHold(ax, wasHolding)
if isvalid(ax) && ~wasHolding
    hold(ax, 'off');
end
end

function points = localTransform(localPoints, rotation, position)
points = (rotation * localPoints')' + position;
end

function color = localThrustColor(thrustRatio)
ratio = max(0, min(1.2, thrustRatio)) / 1.2;
color = max(0, min(1, [0.1 + 0.8 * ratio, 0.55 * (1 - ratio) + 0.2, 0.95 * (1 - ratio) + 0.1]));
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
