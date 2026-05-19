function tests = test_cable_rendering
tests = functiontests(localfunctions);
end

function testCableCurveSagsMoreAtLowTension(testCase)
fig = figure('Visible', 'off');
cleanup = onCleanup(@() close(fig));
ax = axes(fig);
hold(ax, 'on');

lowHandle = fc_render_cable_curve(ax, [0 0 0], [2 0 2], 0.05, struct('samples', 31));
highHandle = fc_render_cable_curve(ax, [0 1 0], [2 1 2], 1.0, struct('samples', 31));

lowZ = lowHandle.ZData;
highZ = highHandle.ZData;
midIndex = ceil(numel(lowZ) / 2);
verifyLessThan(testCase, lowZ(midIndex), highZ(midIndex));
verifyNumElements(testCase, lowZ, 31);
end

function testCableCurveIgnoresDeletedAxes(testCase)
fig = figure('Visible', 'off');
ax = axes(fig);
delete(ax);
cleanup = onCleanup(@() close(fig));

handles = fc_render_cable_curve(ax, [0 0 0], [1 0 1], 0.5, struct());

verifyEmpty(testCase, handles);
end
