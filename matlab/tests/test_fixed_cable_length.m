function tests = test_fixed_cable_length
tests = functiontests(localfunctions);
end

function testSimulationDoesNotStretchCables(testCase)
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenario = fc_load_scenario(fullfile(rootDir, 'configs', 'scenarios', 'hover_lift_fc30.json'));
scenario.solver.t_end_s = 1.0;
scenario.solver.dt_s = 0.1;

result = fc_simulate_scenario(scenario);
maxLength = localMaxCableLength(result, scenario);

verifyLessThanOrEqual(testCase, maxLength, scenario.cables.length_m + 1e-6);
end

function maxLength = localMaxCableLength(result, scenario)
if isfield(result, 'cableLengthsM') && ~isempty(result.cableLengthsM)
    maxLength = max(result.cableLengthsM(:));
    return;
end

attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end

payload = result.payloadPosition;
uav = result.uavPosition;
maxLength = 0.0;
for sampleIndex = 1:size(payload, 1)
    for uavIndex = 1:size(uav, 2)
        attachment = payload(sampleIndex, :) + attachPoints(uavIndex, :);
        uavPosition = reshape(uav(sampleIndex, uavIndex, :), 1, []);
        maxLength = max(maxLength, norm(uavPosition - attachment));
    end
end
end
