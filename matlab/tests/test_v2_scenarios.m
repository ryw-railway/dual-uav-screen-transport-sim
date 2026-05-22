function tests = test_v2_scenarios
tests = functiontests(localfunctions);
end

function testNewScenarioFilesLoad(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioNames = {
    'straight_transport_fc30.json'
    'yaw_spin_transport_fc30.json'
    'slit_passage_fc30.json'
    'complex_course_fc100.json'
};

for index = 1:numel(scenarioNames)
    scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', scenarioNames{index}));
    diagnostics = fc_validate_scenario(scenario);
    verifyEmpty(testCase, diagnostics.warnings);
end
end

function testSlitPassageComputesObstacleClearance(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'slit_passage_fc30.json'));
scenario.solver.t_end_s = 2.0;
scenario.solver.dt_s = 0.1;

result = fc_simulate_scenario(scenario);

verifyTrue(testCase, isfield(result.metrics, 'min_obstacle_clearance_m'));
verifyFalse(testCase, isnan(result.metrics.min_obstacle_clearance_m));
verifyGreaterThan(testCase, result.metrics.min_obstacle_clearance_m, -30.0);
verifyTrue(testCase, isfield(result, 'sceneObstacles'));
verifyGreaterThan(testCase, numel(result.sceneObstacles), 0);
end
