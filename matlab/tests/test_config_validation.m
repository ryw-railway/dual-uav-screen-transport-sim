function tests = test_config_validation
tests = functiontests(localfunctions);
end

function testValidScenarioReturnsDiagnostics(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json');
scenario = fc_load_scenario(scenarioPath);

diagnostics = fc_validate_scenario(scenario);

verifyTrue(testCase, isstruct(diagnostics));
verifyTrue(testCase, isfield(diagnostics, 'warnings'));
verifyEmpty(testCase, diagnostics.warnings);
end

function testInvalidVehicleCountReportsFieldPath(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json');
scenario = fc_load_scenario(scenarioPath);
scenario.vehicle.count = 3;

verifyError(testCase, @() fc_validate_scenario(scenario), 'fc_validate_scenario:invalidScenario');
try
    fc_validate_scenario(scenario);
catch err
    verifyNotEmpty(testCase, strfind(err.message, 'scenario.vehicle.count'));
end
end

function testInvalidGainVectorReportsFieldPath(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json');
scenario = fc_load_scenario(scenarioPath);
scenario.controller.gains.payload_position_kp = [1 2];

verifyError(testCase, @() fc_validate_scenario(scenario), 'fc_validate_scenario:invalidScenario');
try
    fc_validate_scenario(scenario);
catch err
    verifyNotEmpty(testCase, strfind(err.message, 'scenario.controller.gains.payload_position_kp'));
end
end
