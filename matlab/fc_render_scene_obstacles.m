function handles = fc_render_scene_obstacles(ax, obstacles)
%FC_RENDER_SCENE_OBSTACLES Draw lightweight scene obstacles.

handles = gobjects(0);
if isempty(ax) || ~isvalid(ax)
    return;
end
if isempty(obstacles)
    return;
end
if iscell(obstacles)
    obstacles = [obstacles{:}];
end

for idx = 1:numel(obstacles)
    obstacle = obstacles(idx);
    type = char(string(obstacle.type));
    switch type
        case 'slit_gate'
            handles = [handles; localDrawSlitGate(ax, obstacle)]; %#ok<AGROW>
        case 'box'
            handles = [handles; localDrawBox(ax, obstacle)]; %#ok<AGROW>
    end
end
end

function handles = localDrawSlitGate(ax, obstacle)
center = localField(obstacle, 'center_m', [0 0 0]);
normalAxis = char(string(localField(obstacle, 'normal_axis', 'x')));
halfWidth = localField(obstacle, 'half_width_m', 1.0);
halfHeight = localField(obstacle, 'half_height_m', 1.0);
axisIndex = find('xyz' == normalAxis, 1);
lateralAxes = setdiff(1:3, axisIndex);
corners = zeros(5, 3);
corners(:, axisIndex) = center(axisIndex);
corners(:, lateralAxes) = [
    -halfWidth -halfHeight
    halfWidth -halfHeight
    halfWidth halfHeight
    -halfWidth halfHeight
    -halfWidth -halfHeight
] + center(lateralAxes);
handles = plot3(ax, corners(:, 1), corners(:, 2), corners(:, 3), '-', 'Color', [0.25 0.25 0.25], 'LineWidth', 2.0);
end

function handles = localDrawBox(ax, obstacle)
center = localField(obstacle, 'center_m', [0 0 0]);
sizeValue = localField(obstacle, 'size_m', [1 1 1]);
[x, y, z] = ndgrid([-0.5 0.5], [-0.5 0.5], [-0.5 0.5]);
vertices = [x(:), y(:), z(:)] .* sizeValue + center;
edges = [
    1 2; 1 3; 1 5; 2 4; 2 6; 3 4; 3 7; 4 8; 5 6; 5 7; 6 8; 7 8
];
handles = gobjects(size(edges, 1), 1);
for edgeIndex = 1:size(edges, 1)
    pair = edges(edgeIndex, :);
    handles(edgeIndex) = plot3(ax, vertices(pair, 1), vertices(pair, 2), vertices(pair, 3), '-', ...
        'Color', [0.45 0.18 0.12], 'LineWidth', 1.4);
end
end

function value = localField(inputStruct, fieldName, defaultValue)
if isfield(inputStruct, fieldName)
    value = inputStruct.(fieldName);
else
    value = defaultValue;
end
if isnumeric(value)
    value = reshape(value, 1, []);
end
end
