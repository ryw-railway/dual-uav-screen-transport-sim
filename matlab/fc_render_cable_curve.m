function handle = fc_render_cable_curve(ax, payloadPoint, uavPoint, tensionRatio, options)
%FC_RENDER_CABLE_CURVE Render a visually flexible cable between payload and UAV.

handle = gobjects(0);
if isempty(ax) || ~isvalid(ax)
    return;
end
if nargin < 5 || isempty(options)
    options = struct();
end
samples = localField(options, 'samples', 24);
color = localField(options, 'Color', [0.35 0.35 0.35]);
lineWidth = localField(options, 'LineWidth', 1.4);
cableLength = localField(options, 'CableLengthM', []);

payloadPoint = reshape(payloadPoint, 1, []);
uavPoint = reshape(uavPoint, 1, []);
tensionRatio = max(0, min(1, tensionRatio));

midPoint = 0.5 .* (payloadPoint + uavPoint);
span = norm(uavPoint - payloadPoint);
if isempty(cableLength)
    slack = max(0.08 * span, 0.08);
else
    slack = max(0.0, cableLength - span);
end
sag = (1 - tensionRatio) * slack;
controlPoint = midPoint + [0 0 -sag];

t = linspace(0, 1, max(3, round(samples)))';
points = (1 - t).^2 .* payloadPoint + 2 .* (1 - t) .* t .* controlPoint + t.^2 .* uavPoint;
handle = plot3(ax, points(:, 1), points(:, 2), points(:, 3), '-', ...
    'Color', color, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
end

function value = localField(options, fieldName, defaultValue)
value = defaultValue;
if isfield(options, fieldName) && ~isempty(options.(fieldName))
    value = options.(fieldName);
end
end
