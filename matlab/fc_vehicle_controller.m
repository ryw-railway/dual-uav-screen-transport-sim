function command = fc_vehicle_controller(vehicleState, target, scenario, vehicleIndex, cableTensionN)
%FC_VEHICLE_CONTROLLER Self-stabilized cascaded controller for one UAV.

if nargin < 5
    cableTensionN = 0.0;
end

gravity = 9.81;
vehicleMass = scenario.vehicle.mass_kg;
gains = scenario.controller.gains;
rawCableForceFeedforwardN = localCableForceVector(cableTensionN) .* localCableForceFeedforwardGain(gains);
cableForceN = localFilteredCableForceFeedforward(rawCableForceFeedforwardN, target, gains);

controllerMode = localControllerMode(scenario);
selfStabilizeEnabled = fc_controller_self_stabilize_enabled(scenario);
isPx4Like = localIsPx4Like(controllerMode);
positionKp = localGain(gains, 'vehicle_position_kp', [0.7 0.7 0.9]);
positionKd = localGain(gains, 'vehicle_position_kd', [1.6 1.6 2.0]);
velocityKp = localGain(gains, 'vehicle_velocity_kp', positionKd);
velocityKi = localGain(gains, 'vehicle_velocity_ki', [0 0 0]);
attitudeKp = localGain(gains, 'vehicle_attitude_kp', [5.0 5.0 2.5]);
rateKd = localGain(gains, 'vehicle_rate_kd', [1.8 1.8 0.9]);
integralLimit = localGain(gains, 'vehicle_integral_limit', [1.0 1.0 0.8]);

positionTarget = localTargetVector(target, 'position_sp', 'position', localRow(vehicleState.position));
velocityTarget = localTargetVector(target, 'velocity_sp', 'velocity', [0 0 0]);
feedforwardAccel = localTargetVector(target, 'feedforward_accel_sp', 'feedforward_accel', [0 0 0]);
positionError = positionTarget - localRow(vehicleState.position);
velocityError = velocityTarget - localRow(vehicleState.velocity);
dt = localTargetField(target, 'dt_s', 0.02);
previousIntegral = localTargetField(target, 'controller_integral', [0 0 0]);
previousIntegral = max(-integralLimit, min(integralLimit, localRow(previousIntegral)));

requestedMode = localRequestedControlMode(target, controllerMode);
safetyLimited = localSafetyLimited(target, scenario);
emergencyHold = selfStabilizeEnabled && localEmergencyActive(vehicleState, target, scenario);

if emergencyHold
    actualMode = 'emergency_hold';
    positionSetpoint = localRow(vehicleState.position);
    velocitySetpoint = [0 0 0];
    integralCandidate = previousIntegral;
    desiredAccel = [0 0 0];
elseif isPx4Like
    actualMode = requestedMode;
    positionSetpoint = positionTarget;
    velocitySetpoint = velocityTarget + positionKp .* positionError;
    [velocitySetpoint, velocityWasLimited] = localLimitNorm(velocitySetpoint, localVehicleLimit(scenario, 'max_velocity_mps', inf));
    velocityError = velocitySetpoint - localRow(vehicleState.velocity);
    integralCandidate = previousIntegral + velocityError .* max(dt, 0);
    integralCandidate = max(-integralLimit, min(integralLimit, integralCandidate));
    desiredAccel = velocityKp .* velocityError + velocityKi .* integralCandidate + feedforwardAccel;
    [desiredAccel, accelWasLimited] = localLimitNorm(desiredAccel, localVehicleLimit(scenario, 'max_accel_mps2', inf));
    safetyLimited = safetyLimited || velocityWasLimited || accelWasLimited;
else
    actualMode = requestedMode;
    positionSetpoint = positionTarget;
    velocitySetpoint = velocityTarget;
    integralCandidate = previousIntegral;
    desiredAccel = positionKp .* positionError + positionKd .* velocityError;
end

yaw = 0.0;
if isfield(target, 'yaw_sp')
    yaw = target.yaw_sp;
elseif isfield(target, 'yaw')
    yaw = target.yaw;
end
maxTiltRad = localVehicleLimit(scenario, 'max_tilt_rad', pi / 6);
maxLateralAccel = 9.81 * tan(maxTiltRad);
compensatedAccel = desiredAccel - cableForceN ./ max(vehicleMass, eps);
preTiltAccel = compensatedAccel;
compensatedAccel(1:2) = max(-maxLateralAccel, min(maxLateralAccel, compensatedAccel(1:2)));
compensatedAccel(3) = max(-0.6 * gravity, min(0.8 * gravity, compensatedAccel(3)));
safetyLimited = safetyLimited || any(abs(preTiltAccel - compensatedAccel) > 1e-9);
bodyFrameLateralAccel = localWorldToYawFrame(compensatedAccel(1:2), yaw);
desiredRoll = max(-maxTiltRad, min(maxTiltRad, -bodyFrameLateralAccel(2) / gravity));
desiredPitch = max(-maxTiltRad, min(maxTiltRad, bodyFrameLateralAccel(1) / gravity));
desiredEuler = [desiredRoll, desiredPitch, yaw];

attitudeError = localWrapAngle(desiredEuler - localRow(vehicleState.euler));
rateSetpoint = [0 0 0];
rateError = rateSetpoint - localRow(vehicleState.bodyRate);
torque = attitudeKp .* attitudeError + rateKd .* rateError;
maxTorque = localRow(scenario.vehicle.max_body_torque_nm);
torque = max(-maxTorque, min(maxTorque, torque));

verticalAccel = compensatedAccel(3);
rawThrust = vehicleMass * (gravity + verticalAccel);
thrust = max(0.0, min(scenario.vehicle.max_total_thrust_n, rawThrust));
thrustSaturated = abs(thrust - rawThrust) > 1e-9;
safetyLimited = safetyLimited || thrustSaturated;
if thrustSaturated && isPx4Like
    controllerIntegral = previousIntegral;
else
    controllerIntegral = integralCandidate;
end

command = struct();
command.thrust_n = thrust;
command.torque_nm = torque;
command.desired_euler_rad = desiredEuler;
command.attitude_setpoint_rad = desiredEuler;
command.attitude_error_rad = attitudeError;
command.rate_error_rad_s = rateError;
command.rate_setpoint_rad_s = rateSetpoint;
command.desired_accel_mps2 = desiredAccel;
command.compensated_accel_mps2 = compensatedAccel;
command.cable_force_feedforward_n = cableForceN;
command.raw_cable_force_feedforward_n = rawCableForceFeedforwardN;
command.controller_integral = controllerIntegral;
command.thrust_saturated = thrustSaturated;
command.controller_mode = controllerMode;
command.control_mode = actualMode;
command.self_stabilize_active = selfStabilizeEnabled;
command.position_setpoint = positionSetpoint;
command.velocity_setpoint = velocitySetpoint;
command.safety_limited = safetyLimited;
command.emergency_hold_active = emergencyHold;
command.vehicle_index = vehicleIndex;
end

function row = localRow(value)
row = reshape(value, 1, []);
end

function force = localCableForceVector(value)
if isscalar(value)
    force = [0 0 -double(value)];
else
    force = reshape(double(value), 1, []);
    force = [force, zeros(1, max(0, 3 - numel(force)))];
    force = force(1:3);
end
end

function gain = localCableForceFeedforwardGain(gains)
gain = [1 1 1];
if isfield(gains, 'vehicle_cable_force_feedforward_gain')
    gain = localRow(gains.vehicle_cable_force_feedforward_gain);
    if isscalar(gain)
        gain = [gain gain gain];
    end
    gain = [gain, ones(1, max(0, 3 - numel(gain)))];
    gain = max(0.0, min(1.0, gain(1:3)));
end
end

function filtered = localFilteredCableForceFeedforward(rawForce, target, gains)
filtered = reshape(rawForce, 1, []);
hasPrevious = isfield(target, 'cable_force_feedforward_prev_n') && ~isempty(target.cable_force_feedforward_prev_n);
if hasPrevious
    previous = localRow(target.cable_force_feedforward_prev_n);
else
    previous = filtered;
end
previous = [previous, zeros(1, max(0, 3 - numel(previous)))];
previous = previous(1:3);
dt = max(double(localTargetField(target, 'dt_s', 0.0)), 0.0);

tau = localScalarGain(gains, 'vehicle_cable_force_filter_tau_s', 0.0);
slewLimit = localScalarGain(gains, 'vehicle_cable_force_slew_limit_nps', inf);
if hasPrevious && dt <= 0 && (tau > 0 || (isfinite(slewLimit) && slewLimit > 0))
    filtered = previous;
    return;
end
if tau > 0 && dt > 0
    alpha = max(0.0, min(1.0, dt ./ tau));
    filtered = previous + alpha .* (filtered - previous);
end

if isfinite(slewLimit) && slewLimit > 0 && dt > 0
    maxStep = slewLimit .* dt;
    delta = max(-maxStep, min(maxStep, filtered - previous));
    filtered = previous + delta;
end
end

function value = localScalarGain(gains, fieldName, defaultValue)
value = defaultValue;
if isfield(gains, fieldName) && ~isempty(gains.(fieldName))
    candidate = double(gains.(fieldName));
    if isscalar(candidate)
        value = candidate;
    end
end
end

function value = localGain(gains, fieldName, defaultValue)
if isfield(gains, fieldName)
    value = localRow(gains.(fieldName));
else
    value = defaultValue;
end
end

function value = localTargetField(target, fieldName, defaultValue)
value = defaultValue;
if isfield(target, fieldName) && ~isempty(target.(fieldName))
    value = target.(fieldName);
end
end

function value = localTargetVector(target, preferredField, fallbackField, defaultValue)
value = defaultValue;
if isfield(target, preferredField) && ~isempty(target.(preferredField))
    value = target.(preferredField);
elseif isfield(target, fallbackField) && ~isempty(target.(fallbackField))
    value = target.(fallbackField);
end
value = localRow(value);
end

function mode = localRequestedControlMode(target, controllerMode)
mode = 'position_hold';
if strcmp(controllerMode, 'px4_self_stabilized_load_transport')
    mode = 'load_transport';
end
if isfield(target, 'control_mode') && ~isempty(target.control_mode)
    mode = char(string(target.control_mode));
end
end

function tf = localIsPx4Like(controllerMode)
tf = strcmp(controllerMode, 'px4_pid_like') || strcmp(controllerMode, 'px4_self_stabilized_load_transport');
end

function mode = localControllerMode(scenario)
mode = 'geometric_position';
if isfield(scenario, 'controller') && isfield(scenario.controller, 'vehicle_tracking')
    mode = char(string(scenario.controller.vehicle_tracking));
end
end

function value = localVehicleLimit(scenario, fieldName, defaultValue)
value = defaultValue;
if isfield(scenario.vehicle, 'dynamics') && isfield(scenario.vehicle.dynamics, fieldName)
    value = scenario.vehicle.dynamics.(fieldName);
end
end

function [value, limited] = localLimitNorm(value, limitValue)
limited = false;
limitValue = localRow(limitValue);
if isempty(limitValue) || any(~isfinite(limitValue)) || all(limitValue <= 0)
    return;
end
limitValue = max(limitValue);
normValue = norm(value);
if normValue > limitValue && normValue > 1e-12
    value = value ./ normValue .* limitValue;
    limited = true;
end
end

function limited = localSafetyLimited(target, scenario)
limited = false;
if ~isfield(target, 'safety_context') || isempty(target.safety_context)
    return;
end
safety = target.safety_context;
minUav = localVehicleLimit(scenario, 'min_uav_separation_m', 1.1);
minPayload = localVehicleLimit(scenario, 'min_payload_clearance_m', 0.65);
if isfield(safety, 'min_uav_distance_m') && safety.min_uav_distance_m < minUav
    limited = true;
end
if isfield(safety, 'min_payload_clearance_m') && safety.min_payload_clearance_m < minPayload
    limited = true;
end
if isfield(safety, 'safety_limited') && logical(safety.safety_limited)
    limited = true;
end
end

function emergency = localEmergencyActive(vehicleState, target, scenario)
maxTilt = localVehicleLimit(scenario, 'max_tilt_rad', pi / 6);
maxRate = localRow(localVehicleLimit(scenario, 'max_body_rate_rads', [3 3 2]));
euler = localRow(vehicleState.euler);
bodyRate = localRow(vehicleState.bodyRate);
emergency = norm(euler(1:2)) > 1.45 * maxTilt || any(abs(bodyRate) > 1.15 .* maxRate);
if isfield(target, 'safety_context') && isfield(target.safety_context, 'force_emergency')
    emergency = emergency || logical(target.safety_context.force_emergency);
end
end

function wrapped = localWrapAngle(angleValue)
wrapped = mod(angleValue + pi, 2 * pi) - pi;
end

function bodyAccel = localWorldToYawFrame(worldAccel, yaw)
worldAccel = localRow(worldAccel);
cy = cos(yaw);
sy = sin(yaw);
bodyAccel = [
    cy * worldAccel(1) + sy * worldAccel(2), ...
    -sy * worldAccel(1) + cy * worldAccel(2)
];
end
