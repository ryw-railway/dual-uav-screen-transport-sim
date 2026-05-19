function fc_plot_results(result, scenario, figDir)
%FC_PLOT_RESULTS Generate default figure set.

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1200, 720]);
tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
desiredPosition = localDesiredPosition(result);
plot3(desiredPosition(:, 1), desiredPosition(:, 2), desiredPosition(:, 3), '--', 'LineWidth', 1.5);
hold on;
plot3(result.payloadPosition(:, 1), result.payloadPosition(:, 2), result.payloadPosition(:, 3), 'LineWidth', 2.0);
grid on;
xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
title('3D Payload Center-of-Mass Trajectory');
legend({'Desired', 'Payload COM'}, 'Location', 'best');

nexttile;
plot(result.time, result.swingAngleRad * 180 / pi, 'LineWidth', 1.8);
grid on;
xlabel('Time (s)');
ylabel('Swing (deg)');
title(sprintf('Swing Angle | %s', scenario.controller.anti_swing_mode));

nexttile;
plot(result.time, result.vehicleThrustRatio, 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Thrust ratio');
title('Vehicle Thrust Usage');
legend({'V1', 'V2', 'V3', 'V4'}, 'Location', 'best');

nexttile;
plot(result.time, result.tensions, 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('张力 (N)');
title('吊索张力');
legend({'C1', 'C2', 'C3', 'C4'}, 'Location', 'best');

exportgraphics(fig, fullfile(figDir, 'summary.png'), 'Resolution', 180);
close(fig);
end

function desiredPosition = localDesiredPosition(result)
if isfield(result, 'desiredPosition') && ~isempty(result.desiredPosition)
    desiredPosition = result.desiredPosition;
else
    desiredPosition = result.referencePosition;
end
end
