function tests = test_app_localization_and_scenarios
tests = functiontests(localfunctions);
end

function testAppInitialTextUsesReadableChinese(testCase)
app = fc_launch_app();
cleanup = onCleanup(@() localCloseApp(app));

verifyEqual(testCase, app.UIFigure.Name, '多机协同吊运科研仿真平台');
verifyTrue(testCase, startsWith(string(app.FrameLabel.Text), "帧 "));
verifyFalse(testCase, localContainsMojibake(app.UIFigure.Name));
verifyFalse(testCase, localContainsMojibake(app.FrameLabel.Text));
verifyFalse(testCase, localContainsMojibake(app.StatusLabel.Text));
end

function testLegendsDoNotAutoCollectAnimationGraphics(testCase)
app = fc_launch_app();
cleanup = onCleanup(@() localCloseApp(app));

rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));
scenario.solver.t_end_s = 0.3;
scenario.solver.dt_s = 0.1;
app.State.scenario = scenario;
app.State.result = fc_simulate_scenario(scenario);

app.RenderResultForTest(app.State.result, scenario);

legends = findobj(app.UIFigure, 'Type', 'legend');
verifyGreaterThanOrEqual(testCase, numel(legends), 2);
for idx = 1:numel(legends)
    verifyEqual(testCase, string(legends(idx).AutoUpdate), "off");
end
end

function testScenarioDescriptionsAreChineseAndLoadable(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioDir = fullfile(rootDir, 'configs', 'scenarios');
files = dir(fullfile(scenarioDir, '*.json'));

verifyGreaterThan(testCase, numel(files), 0);
for idx = 1:numel(files)
    path = fullfile(files(idx).folder, files(idx).name);
    raw = jsondecode(fileread(path));
    scenario = fc_load_scenario(path);
    diagnostics = fc_validate_scenario(scenario);

    verifyEmpty(testCase, diagnostics.warnings, files(idx).name);
    verifyTrue(testCase, isfield(raw.meta, 'description'), files(idx).name);
    verifyTrue(testCase, localContainsChinese(raw.meta.description), files(idx).name);
    verifyFalse(testCase, localContainsEnglishLongDescription(raw.meta.description), files(idx).name);
end
end

function testHorizontalGapScenarioHasObstacleMetrics(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'horizontal_gap_fc30.json'));
scenario.solver.t_end_s = 2.0;
scenario.solver.dt_s = 0.1;

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result, 'sceneObstacles'));
verifyGreaterThan(testCase, numel(result.sceneObstacles), 0);
verifyTrue(testCase, isfield(result.metrics, 'min_obstacle_clearance_m'));
verifyFalse(testCase, isnan(result.metrics.min_obstacle_clearance_m));
end

function testFc200ScenarioIsRetainedAsCalibrationStudy(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'fc200_box_lift_100kg.json'));

verifyEqual(testCase, string(scenario.meta.status), "needs_calibration");
verifyFalse(testCase, scenario.meta.recommended);
verifyTrue(testCase, scenario.controller.self_stabilize_enabled);
verifyEqual(testCase, string(scenario.controller.vehicle_tracking), "px4_self_stabilized_load_transport");
verifyEqual(testCase, string(scenario.reference.planning_mode), "mass_inertia_conservative");
verifyTrue(testCase, scenario.reference.payload_mass_speed_scale_enabled);
verifyEqual(testCase, string(scenario.solver.stop_condition), "payload_settled_at_final");
verifyLessThanOrEqual(testCase, scenario.solver.terminal_position_tolerance_m, 0.5);
verifyLessThanOrEqual(testCase, scenario.solver.terminal_speed_tolerance_mps, 0.25);
verifyLessThanOrEqual(testCase, scenario.solver.terminal_attitude_tolerance_rad, 0.25);
end

function testAppDefaultScenarioListShowsCoreScenariosOnly(testCase)
app = fc_launch_app();
cleanup = onCleanup(@() localCloseApp(app));

items = string(app.ScenarioDropDown.Items);
expectedCore = [
    "dual_screen_rigid_transport.json"
    "hover_lift_fc30.json"
    "straight_transport_fc30.json"
    "turn_transport_fc100.json"
    "slit_passage_fc30.json"
    "horizontal_gap_fc30.json"
    "fc200_box_lift_100kg.json"
];
hiddenAdvanced = [
    "complex_course_fc100.json"
    "yaw_spin_transport_fc30.json"
    "fault_derate_fc200_hypothesis.json"
];

for index = 1:numel(expectedCore)
    verifyTrue(testCase, any(items == expectedCore(index)), expectedCore(index));
end
for index = 1:numel(hiddenAdvanced)
    verifyFalse(testCase, any(items == hiddenAdvanced(index)), hiddenAdvanced(index));
end
end

function tf = localContainsChinese(value)
tf = ~isempty(regexp(char(string(value)), '[一-龥]', 'once'));
end

function tf = localContainsMojibake(value)
tf = ~isempty(regexp(char(string(value)), '鍥|甯|鈫|�', 'once'));
end

function tf = localContainsEnglishLongDescription(value)
text = char(string(value));
tf = ~isempty(regexp(text, '[A-Za-z]{8,}', 'once'));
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
