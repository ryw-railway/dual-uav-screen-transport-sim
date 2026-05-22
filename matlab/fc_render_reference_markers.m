function handles = fc_render_reference_markers(ax, scenario, options)
%FC_RENDER_REFERENCE_MARKERS Render waypoint and goal markers for a scenario.

if nargin < 3 || isempty(options)
    options = struct();
end
handles = struct('path', gobjects(0), 'waypoints', gobjects(0), 'goal', gobjects(0));
if ~isfield(scenario, 'reference') || ~isfield(scenario.reference, 'waypoints') || isempty(scenario.reference.waypoints)
    return;
end

waypoints = scenario.reference.waypoints;
if iscell(waypoints)
    waypoints = cell2mat(waypoints);
end
waypoints = double(waypoints);
if size(waypoints, 2) < 3 || isempty(waypoints)
    return;
end

zOffset = localOption(options, 'ZOffset', 0.0);
markerZ = waypoints(:, 3) + zOffset;
held = ishold(ax);
hold(ax, 'on');
handles.path = plot3(ax, waypoints(:, 1), waypoints(:, 2), markerZ, '-', ...
    'Color', [0.18 0.28 0.78], 'LineWidth', 1.5, 'DisplayName', '航点连线');
handles.waypoints = scatter3(ax, waypoints(:, 1), waypoints(:, 2), markerZ, 46, ...
    [1.0 0.78 0.12], 'filled', 'Marker', 'o', ...
    'MarkerEdgeColor', [0.15 0.10 0.02], 'DisplayName', '航点');
goal = waypoints(end, :);
handles.goal = scatter3(ax, goal(1), goal(2), goal(3) + zOffset, 120, ...
    [0.86 0.08 0.10], 'filled', 'Marker', 'p', ...
    'MarkerEdgeColor', [0.15 0.02 0.02], 'LineWidth', 1.0, 'DisplayName', '目标点');
if ~held
    hold(ax, 'off');
end
end

function value = localOption(options, fieldName, defaultValue)
value = defaultValue;
if isfield(options, fieldName) && ~isempty(options.(fieldName))
    value = options.(fieldName);
end
end
