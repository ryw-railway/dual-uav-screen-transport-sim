function [scale, visualRadiusM] = fc_uav_visual_scale(scenario)
%FC_UAV_VISUAL_SCALE Compute quadrotor render scale from visual/safety radius.

outerRadiusPerScale = 1.18;
visualRadiusM = localDefaultVisualRadius(scenario);

if isfield(scenario, 'vehicle') && isfield(scenario.vehicle, 'visual') && ...
        isfield(scenario.vehicle.visual, 'radius_m') && ~isempty(scenario.vehicle.visual.radius_m)
    visualRadiusM = scenario.vehicle.visual.radius_m;
end

minSeparation = localMinUavSeparation(scenario);
if isfinite(minSeparation) && minSeparation > 0
    visualRadiusM = min(visualRadiusM, 0.42 * minSeparation);
end

scale = visualRadiusM / outerRadiusPerScale;
end

function radius = localDefaultVisualRadius(scenario)
radius = 0.50;
if isfield(scenario, 'vehicle') && isfield(scenario.vehicle, 'preset')
    preset = lower(char(string(scenario.vehicle.preset)));
    if contains(preset, 'fc200')
        radius = 0.85;
    elseif contains(preset, 'fc100')
        radius = 0.62;
    elseif contains(preset, 'fc30')
        radius = 0.45;
    end
end
end

function value = localMinUavSeparation(scenario)
value = inf;
if isfield(scenario, 'vehicle') && isfield(scenario.vehicle, 'dynamics') && ...
        isfield(scenario.vehicle.dynamics, 'min_uav_separation_m')
    value = scenario.vehicle.dynamics.min_uav_separation_m;
elseif isfield(scenario, 'vehicle') && isfield(scenario.vehicle, 'preset')
    preset = lower(char(string(scenario.vehicle.preset)));
    if contains(preset, 'fc200')
        value = 2.0;
    elseif contains(preset, 'fc100')
        value = 1.5;
    elseif contains(preset, 'fc30')
        value = 1.1;
    end
end
end
