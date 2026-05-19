function tests = test_app_layout_helpers
tests = functiontests(localfunctions);
end

function testAppHasTopViewAndLoadsGustScenario(testCase)
app = fc_launch_app();
cleanup = onCleanup(@() localCloseApp(app));

verifyTrue(testCase, isfield(app, 'TrajectoryAxes'));
verifyTrue(testCase, isfield(app, 'TopViewAxes'));
verifyTrue(testCase, isvalid(app.TrajectoryAxes));
verifyTrue(testCase, isvalid(app.TopViewAxes));

app.ScenarioDropDown.Value = 'turn_transport_fc100.json';
verifyWarningFree(testCase, @() app.ScenarioDropDown.ValueChangedFcn(app.ScenarioDropDown, []));
verifyEqual(testCase, size(app.GustTable.Data, 2), 5);
verifyGreaterThan(testCase, size(app.GustTable.Data, 1), 0);
end

function localCloseApp(app)
try
    if isfield(app, 'UIFigure') && isvalid(app.UIFigure)
        delete(app.UIFigure);
    end
    delete(timerfindall);
catch
end
end
