function handles = fc_render_payload_screen(ax, payloadPosition, payloadEulerRad, scenario, options)
%FC_RENDER_PAYLOAD_SCREEN Render a suspended rigid display panel payload.

handles = {};
if isempty(ax) || ~isvalid(ax)
    return;
end
if nargin < 5 || isempty(options)
    options = struct();
end

panelOptions = options;
panelOptions.FaceColor = localField(options, 'FaceColor', [0.08 0.11 0.14]);
panelOptions.FaceAlpha = localField(options, 'FaceAlpha', 0.82);
panelOptions.EdgeColor = localField(options, 'EdgeColor', [0.55 0.72 0.90]);
panelOptions.ShowCenterOfMass = localField(options, 'ShowCenterOfMass', true);
panelOptions.ShowCenterOfMassLabel = localField(options, 'ShowCenterOfMassLabel', true);
handles = fc_render_payload_box(ax, payloadPosition, payloadEulerRad, scenario, panelOptions);

screenFrame = localScreenFrame(payloadPosition, payloadEulerRad, scenario);
wasHolding = ishold(ax);
hold(ax, 'on');
cleanup = onCleanup(@() localRestoreHold(ax, wasHolding));

bezelHandle = plot3(ax, screenFrame(:, 1), screenFrame(:, 2), screenFrame(:, 3), '-', ...
    'Color', [0.55 0.82 1.0], 'LineWidth', 1.5);
handles{end + 1} = bezelHandle;
end

function frame = localScreenFrame(payloadPosition, payloadEulerRad, scenario)
payloadPosition = reshape(payloadPosition, 1, []);
payloadEulerRad = reshape(payloadEulerRad, 1, []);
sizeM = reshape(scenario.payload.size_m, 1, []);
halfWidth = sizeM(1) / 2;
halfHeight = sizeM(3) / 2;
frontY = -sizeM(2) / 2 - 0.003;
localFrame = [
    -halfWidth frontY -halfHeight
    halfWidth frontY -halfHeight
    halfWidth frontY halfHeight
    -halfWidth frontY halfHeight
    -halfWidth frontY -halfHeight
];
centerOfMassBody = [0 0 0];
if isfield(scenario.payload, 'center_of_mass_body_m')
    centerOfMassBody = reshape(scenario.payload.center_of_mass_body_m, 1, []);
end
rotation = localRotationMatrix(payloadEulerRad);
frame = (rotation * (localFrame - centerOfMassBody)')' + payloadPosition;
end

function localRestoreHold(ax, wasHolding)
if isvalid(ax) && ~wasHolding
    hold(ax, 'off');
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
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr + cy * sr
    -sp, cp * sr, cp * cr
];
end
