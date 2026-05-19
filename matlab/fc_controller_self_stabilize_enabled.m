function enabled = fc_controller_self_stabilize_enabled(scenario)
%FC_CONTROLLER_SELF_STABILIZE_ENABLED Return self-stabilize default.

enabled = true;
if isfield(scenario, 'controller') && isfield(scenario.controller, 'self_stabilize_enabled')
    enabled = logical(scenario.controller.self_stabilize_enabled);
end
end
