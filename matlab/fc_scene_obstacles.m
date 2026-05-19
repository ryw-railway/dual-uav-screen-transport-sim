function obstacles = fc_scene_obstacles(scenario)
%FC_SCENE_OBSTACLES Return optional scene obstacles from a scenario.

obstacles = struct([]);
if isfield(scenario, 'scene') && isfield(scenario.scene, 'obstacles') && ~isempty(scenario.scene.obstacles)
    raw = scenario.scene.obstacles;
    if iscell(raw)
        obstacles = [raw{:}];
    else
        obstacles = raw;
    end
end
end
