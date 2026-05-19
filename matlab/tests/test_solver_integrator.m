function tests = test_solver_integrator
tests = functiontests(localfunctions);
end

function testEulerAndRk4BothRunAndDiffer(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath = fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json');
scenario = fc_load_scenario(scenarioPath);
scenario.solver.dt_s = 0.2;

eulerScenario = scenario;
eulerScenario.solver.integrator = 'euler';
rk4Scenario = scenario;
rk4Scenario.solver.integrator = 'rk4';

eulerResult = fc_simulate_scenario(eulerScenario);
rk4Result = fc_simulate_scenario(rk4Scenario);

verifyGreaterThan(testCase, eulerResult.metrics.final_altitude_m, 1.0);
verifyGreaterThan(testCase, rk4Result.metrics.final_altitude_m, 1.0);
verifyFalse(testCase, any(isnan(rk4Result.payloadPosition(:))));
verifyFalse(testCase, any(isinf(rk4Result.payloadPosition(:))));
verifyGreaterThan(testCase, abs(eulerResult.metrics.final_altitude_m - rk4Result.metrics.final_altitude_m), 1e-5);
end
