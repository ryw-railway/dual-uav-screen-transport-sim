function [derivative, aux] = fc_payload_dynamics(state, scenario, currentTime, elapsedTime, totalTime, noiseXY)
%FC_PAYLOAD_DYNAMICS Compute simplified cooperative transport state dynamics.

if nargin < 6 || isempty(noiseXY)
    noiseXY = [0, 0];
end

gravity = 9.81;
payloadPosition = reshape(state(1:3), 1, []);
payloadVelocity = reshape(state(4:6), 1, []);
[swingAngle, swingRate] = localSwingState(state);

reference = fc_generate_reference(scenario.reference, elapsedTime, totalTime);
wind = localWindVector(scenario.disturbance, currentTime);

gains = scenario.controller.gains;
positionError = reshape(reference.position, 1, []) - payloadPosition;
velocityError = reshape(reference.velocity, 1, []) - payloadVelocity;
desiredAccel = [0, 0, 0];
if isfield(reference, 'acceleration') && ~isempty(reference.acceleration)
    desiredAccel = reshape(reference.acceleration, 1, []);
end
controlAccelNoGravity = ...
    desiredAccel + ...
    reshape(gains.payload_position_kp, 1, []) .* positionError + ...
    reshape(gains.payload_position_kd, 1, []) .* velocityError;
controlAccelNoGravity = localLimitControlAccel(controlAccelNoGravity, scenario);
controlAccel = controlAccelNoGravity;
controlAccel(3) = controlAccel(3) + gravity;

antiSwingMode = localAntiSwingMode(scenario);
swingComp = fc_anti_swing_compensate(swingAngle, swingRate, antiSwingMode, gains);
if strcmp(antiSwingMode, 'none')
    controlAccel(1) = controlAccel(1) + 0.05 * swingAngle;
else
    controlAccel(1) = controlAccel(1) + 0.03 * swingComp;
end
controlAccel(1:2) = controlAccel(1:2) + reshape(noiseXY, 1, []);

dragGain = scenario.vehicle.drag_coeff_linear;
damping = scenario.cables.damping_gain;
payloadAccel = [
    controlAccel(1) - dragGain * payloadVelocity(1) - 0.06 * wind(1), ...
    controlAccel(2) - dragGain * payloadVelocity(2) - 0.06 * wind(2), ...
    controlAccel(3) - gravity - dragGain * payloadVelocity(3)
];

if strcmp(antiSwingMode, 'none')
    swingStiffness = 1.35;
    swingDamping = 0.14 + damping;
    swingFeedforward = 0.0;
else
    swingStiffness = 2.05;
    swingDamping = 0.14 + damping + 1.5;
    swingFeedforward = 0.6 * swingComp;
end

swingAccel = ...
    -swingStiffness * swingAngle ...
    -swingDamping * swingRate ...
    + 0.04 * wind(1) ...
    + double(strcmp(antiSwingMode, 'none')) * 0.25 * controlAccel(1) ...
    - swingFeedforward ...
    - 0.015 * controlAccel(1);

derivative = [
    payloadVelocity, ...
    payloadAccel, ...
    swingRate, ...
    swingAccel
];

aux = struct();
aux.reference = reference;
aux.wind = wind;
aux.positionError = positionError;
aux.velocityError = velocityError;
aux.controlAccel = controlAccel;
if numel(state) >= 12
    aux.payloadEuler = reshape(state(7:9), 1, []);
    aux.payloadBodyRate = reshape(state(10:12), 1, []);
else
    aux.payloadEuler = [swingAngle, 0, 0];
    aux.payloadBodyRate = [swingRate, 0, 0];
end
end

function wind = localWindVector(disturbanceCfg, currentTime)
wind = reshape(disturbanceCfg.wind_base_mps, 1, []);
if isfield(disturbanceCfg, 'gust_schedule') && ~isempty(disturbanceCfg.gust_schedule)
    gusts = disturbanceCfg.gust_schedule;
    if iscell(gusts)
        gusts = [gusts{:}];
    end
    for idx = 1:numel(gusts)
        gust = gusts(idx);
        if gust.t_start_s <= currentTime && currentTime <= gust.t_end_s
            wind = wind + reshape(gust.vector_mps, 1, []);
        end
    end
end
end

function [swingAngle, swingRate] = localSwingState(state)
if numel(state) >= 12
    euler = reshape(state(7:9), 1, []);
    bodyRate = reshape(state(10:12), 1, []);
    swingAngle = norm(euler(1:2));
    swingRate = norm(bodyRate(1:2));
else
    swingAngle = state(7);
    swingRate = state(8);
end
end

function mode = localAntiSwingMode(scenario)
mode = 'none';
if isfield(scenario, 'controller') && isfield(scenario.controller, 'anti_swing_mode') && ...
        ~isempty(scenario.controller.anti_swing_mode)
    mode = char(string(scenario.controller.anti_swing_mode));
end
end

function accel = localLimitControlAccel(accel, scenario)
limit = [inf, inf, inf];
if isfield(scenario.controller, 'gains') && isfield(scenario.controller.gains, 'payload_control_accel_limit_mps2')
    limit = reshape(scenario.controller.gains.payload_control_accel_limit_mps2, 1, []);
elseif isfield(scenario.reference, 'effective_max_accel_mps2') && scenario.reference.effective_max_accel_mps2 > 0
    limit = [scenario.reference.effective_max_accel_mps2, scenario.reference.effective_max_accel_mps2, 1.5 * scenario.reference.effective_max_accel_mps2];
end
accel = max(-abs(limit), min(abs(limit), accel));
end
