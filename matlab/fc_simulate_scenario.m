function result = fc_simulate_scenario(scenario)
%FC_SIMULATE_SCENARIO Run the coupled UAV-cable-payload transport model.

fc_validate_scenario(scenario);

dt = scenario.solver.dt_s;
tStart = scenario.solver.t_start_s;
tEnd = scenario.solver.t_end_s;
nominalTime = max(tEnd - tStart, dt);
scenario.reference = fc_plan_reference_timing(scenario.reference, scenario, nominalTime);
referenceCompleteTime = scenario.reference.total_duration_s;
[simulationEndTime, terminalConfig] = localSimulationEndTime(scenario, tStart, tEnd, referenceCompleteTime);
totalTime = referenceCompleteTime;

integrator = 'euler';
if isfield(scenario.solver, 'integrator')
    integrator = char(string(scenario.solver.integrator));
end

uavCount = scenario.vehicle.count;
anchors = localFeasibleFormationOffsets(scenario);
baseSpacing = max(anchors(:, 1)) - min(anchors(:, 1));

timeAxis = (tStart:dt:simulationEndTime)';
sampleCount = numel(timeAxis);

payloadPositions = zeros(sampleCount, 3);
referencePositions = zeros(sampleCount, 3);
payloadEulerHistory = zeros(sampleCount, 3);
payloadBodyRateHistory = zeros(sampleCount, 3);
swingHistory = zeros(sampleCount, 1);
tensionHistory = zeros(sampleCount, uavCount);
thrustHistory = zeros(sampleCount, uavCount);
tensionResidualHistory = zeros(sampleCount, 1);
spacingHistory = zeros(sampleCount, 1);
energyHistory = zeros(sampleCount, 1);
uavPositions = zeros(sampleCount, uavCount, 3);
uavVelocities = zeros(sampleCount, uavCount, 3);
uavEulerHistory = zeros(sampleCount, uavCount, 3);
uavBodyRateHistory = zeros(sampleCount, uavCount, 3);
uavThrustCommandHistory = zeros(sampleCount, uavCount);
uavTorqueCommandHistory = zeros(sampleCount, uavCount, 3);
uavActualThrustHistory = zeros(sampleCount, uavCount);
uavActualTorqueHistory = zeros(sampleCount, uavCount, 3);
uavAttitudeErrorHistory = zeros(sampleCount, uavCount, 3);
uavDesiredEulerHistory = zeros(sampleCount, uavCount, 3);
uavRateErrorHistory = zeros(sampleCount, uavCount, 3);
uavControllerIntegralHistory = zeros(sampleCount, uavCount, 3);
uavThrustSaturatedHistory = false(sampleCount, uavCount);
uavControlModeHistory = strings(sampleCount, uavCount);
uavSelfStabilizeHistory = false(sampleCount, uavCount);
uavPositionSetpointHistory = zeros(sampleCount, uavCount, 3);
uavVelocitySetpointHistory = zeros(sampleCount, uavCount, 3);
uavAttitudeSetpointHistory = zeros(sampleCount, uavCount, 3);
uavRateSetpointHistory = zeros(sampleCount, uavCount, 3);
uavSafetyLimitedHistory = false(sampleCount, uavCount);
uavEmergencyHoldHistory = false(sampleCount, uavCount);

noiseStd = scenario.disturbance.sensor_noise_std.position_m;
rng(scenario.meta.random_seed, 'twister');

payloadState = zeros(1, 12);
payloadState(1:6) = [0, 0, 0, 0, 0, 0];
uavStates = zeros(uavCount, 12);
for uavIndex = 1:uavCount
    uavStates(uavIndex, 1:3) = payloadState(1:3) + anchors(uavIndex, :);
end
actualCommands = localInitialActuatorCommands(scenario, uavCount);
controllerIntegrals = zeros(uavCount, 3);
combinedState = localEncodeState(payloadState, uavStates);
sceneObstacles = fc_scene_obstacles(scenario);
terminalHoldElapsed = 0.0;
terminalSettled = false;
terminalReason = "fixed_time";
terminalSettleTime = NaN;
finalSampleIndex = sampleCount;

for sampleIndex = 1:sampleCount
    currentTime = timeAxis(sampleIndex);
    noiseXY = noiseStd .* randn(1, 2);
    subStepCount = max(1, ceil(dt / 0.01));
    subDt = dt / subStepCount;
    for subIndex = 1:subStepCount
        subTime = currentTime + (subIndex - 1) * subDt;
        derivativeFn = @(candidateState, candidateTime) localCoupledDerivative( ...
            candidateState, ...
            scenario, ...
            candidateTime, ...
            tStart, ...
            totalTime, ...
            noiseXY, ...
            actualCommands ...
        );
        combinedState = fc_integrate_step(derivativeFn, combinedState, subTime, subDt, integrator);
        [payloadState, uavStates] = localDecodeState(combinedState, uavCount);
        [payloadState, uavStates] = localClampState(payloadState, uavStates, scenario);
        combinedState = localEncodeState(payloadState, uavStates);
        subSnapshot = localSnapshot( ...
            payloadState, uavStates, scenario, subTime, tStart, totalTime, noiseXY, actualCommands, controllerIntegrals, subDt);
        controllerIntegrals = reshape([subSnapshot.commands.controller_integral], 3, [])';
        actualCommands = localApplyActuatorCommands(actualCommands, subSnapshot.commands, subDt, scenario);
    end

    snapshot = localSnapshot( ...
        payloadState, uavStates, scenario, currentTime, tStart, totalTime, noiseXY, actualCommands, controllerIntegrals, dt);

    payloadPositions(sampleIndex, :) = payloadState(1:3);
    referencePositions(sampleIndex, :) = reshape(snapshot.aux.reference.position, 1, []);
    payloadEulerHistory(sampleIndex, :) = payloadState(7:9);
    payloadBodyRateHistory(sampleIndex, :) = payloadState(10:12);
    swingHistory(sampleIndex) = norm(payloadState(7:8));
    tensionHistory(sampleIndex, :) = snapshot.coupling.tensionsN;
    thrustHistory(sampleIndex, :) = snapshot.thrustRatios;
    tensionResidualHistory(sampleIndex) = snapshot.coupling.tensionForceResidualN;
    spacingHistory(sampleIndex) = max(uavStates(:, 1)) - min(uavStates(:, 1));
    if abs(spacingHistory(sampleIndex)) < eps
        spacingHistory(sampleIndex) = baseSpacing;
    end
    energyHistory(sampleIndex) = sum(snapshot.thrustRatios.^2) * scenario.vehicle.energy_proxy_gain * dt;
    uavPositions(sampleIndex, :, :) = uavStates(:, 1:3);
    uavVelocities(sampleIndex, :, :) = uavStates(:, 4:6);
    uavEulerHistory(sampleIndex, :, :) = uavStates(:, 7:9);
    uavBodyRateHistory(sampleIndex, :, :) = uavStates(:, 10:12);
    uavThrustCommandHistory(sampleIndex, :) = [snapshot.commands.thrust_n];
    uavTorqueCommandHistory(sampleIndex, :, :) = reshape([snapshot.commands.torque_nm], 3, [])';
    uavActualThrustHistory(sampleIndex, :) = [snapshot.actualCommands.thrust_n];
    uavActualTorqueHistory(sampleIndex, :, :) = reshape([snapshot.actualCommands.torque_nm], 3, [])';
    uavAttitudeErrorHistory(sampleIndex, :, :) = reshape([snapshot.commands.attitude_error_rad], 3, [])';
    uavDesiredEulerHistory(sampleIndex, :, :) = reshape([snapshot.commands.desired_euler_rad], 3, [])';
    uavRateErrorHistory(sampleIndex, :, :) = reshape([snapshot.commands.rate_error_rad_s], 3, [])';
    uavControllerIntegralHistory(sampleIndex, :, :) = reshape([snapshot.commands.controller_integral], 3, [])';
    uavThrustSaturatedHistory(sampleIndex, :) = [snapshot.commands.thrust_saturated];
    uavControlModeHistory(sampleIndex, :) = string({snapshot.commands.control_mode});
    uavSelfStabilizeHistory(sampleIndex, :) = [snapshot.commands.self_stabilize_active];
    uavPositionSetpointHistory(sampleIndex, :, :) = reshape([snapshot.commands.position_setpoint], 3, [])';
    uavVelocitySetpointHistory(sampleIndex, :, :) = reshape([snapshot.commands.velocity_setpoint], 3, [])';
    uavAttitudeSetpointHistory(sampleIndex, :, :) = reshape([snapshot.commands.attitude_setpoint_rad], 3, [])';
    uavRateSetpointHistory(sampleIndex, :, :) = reshape([snapshot.commands.rate_setpoint_rad_s], 3, [])';
    uavSafetyLimitedHistory(sampleIndex, :) = [snapshot.commands.safety_limited];
    uavEmergencyHoldHistory(sampleIndex, :) = [snapshot.commands.emergency_hold_active];

    [terminalHoldElapsed, terminalSettledNow] = localTerminalStatus( ...
        payloadState, currentTime, tStart, scenario, terminalConfig, terminalHoldElapsed, dt);
    if terminalSettledNow
        terminalSettled = true;
        terminalReason = "payload_settled";
        terminalSettleTime = currentTime - tStart;
        finalSampleIndex = sampleIndex;
        break;
    end
    if terminalConfig.enabled && currentTime >= simulationEndTime - 1e-12
        terminalReason = "max_time_reached";
        finalSampleIndex = sampleIndex;
        break;
    end
end
if terminalConfig.enabled && ~terminalSettled && finalSampleIndex == sampleCount
    terminalReason = "max_time_reached";
end

timeAxis = timeAxis(1:finalSampleIndex);
payloadPositions = payloadPositions(1:finalSampleIndex, :);
referencePositions = referencePositions(1:finalSampleIndex, :);
payloadEulerHistory = payloadEulerHistory(1:finalSampleIndex, :);
payloadBodyRateHistory = payloadBodyRateHistory(1:finalSampleIndex, :);
swingHistory = swingHistory(1:finalSampleIndex, :);
tensionHistory = tensionHistory(1:finalSampleIndex, :);
thrustHistory = thrustHistory(1:finalSampleIndex, :);
spacingHistory = spacingHistory(1:finalSampleIndex, :);
energyHistory = energyHistory(1:finalSampleIndex, :);
tensionResidualHistory = tensionResidualHistory(1:finalSampleIndex, :);
uavPositions = uavPositions(1:finalSampleIndex, :, :);
uavVelocities = uavVelocities(1:finalSampleIndex, :, :);
uavEulerHistory = uavEulerHistory(1:finalSampleIndex, :, :);
uavBodyRateHistory = uavBodyRateHistory(1:finalSampleIndex, :, :);
uavThrustCommandHistory = uavThrustCommandHistory(1:finalSampleIndex, :);
uavTorqueCommandHistory = uavTorqueCommandHistory(1:finalSampleIndex, :, :);
uavActualThrustHistory = uavActualThrustHistory(1:finalSampleIndex, :);
uavActualTorqueHistory = uavActualTorqueHistory(1:finalSampleIndex, :, :);
uavAttitudeErrorHistory = uavAttitudeErrorHistory(1:finalSampleIndex, :, :);
uavDesiredEulerHistory = uavDesiredEulerHistory(1:finalSampleIndex, :, :);
uavRateErrorHistory = uavRateErrorHistory(1:finalSampleIndex, :, :);
uavControllerIntegralHistory = uavControllerIntegralHistory(1:finalSampleIndex, :, :);
uavThrustSaturatedHistory = uavThrustSaturatedHistory(1:finalSampleIndex, :);
uavControlModeHistory = uavControlModeHistory(1:finalSampleIndex, :);
uavSelfStabilizeHistory = uavSelfStabilizeHistory(1:finalSampleIndex, :);
uavPositionSetpointHistory = uavPositionSetpointHistory(1:finalSampleIndex, :, :);
uavVelocitySetpointHistory = uavVelocitySetpointHistory(1:finalSampleIndex, :, :);
uavAttitudeSetpointHistory = uavAttitudeSetpointHistory(1:finalSampleIndex, :, :);
uavRateSetpointHistory = uavRateSetpointHistory(1:finalSampleIndex, :, :);
uavSafetyLimitedHistory = uavSafetyLimitedHistory(1:finalSampleIndex, :);
uavEmergencyHoldHistory = uavEmergencyHoldHistory(1:finalSampleIndex, :);

result = struct();
result.time = timeAxis;
result.payloadPosition = payloadPositions;
result.payloadCenterOfMassPosition = payloadPositions;
result.payloadEulerRad = payloadEulerHistory;
result.payloadBodyRateRadS = payloadBodyRateHistory;
result.desiredPosition = referencePositions;
result.referencePosition = referencePositions;
result.swingAngleRad = swingHistory;
result.tensions = tensionHistory;
result.tensionForceResidualN = tensionResidualHistory;
result.payloadAttitudeErrorRad = payloadEulerHistory(:, 1:2);
result.graphicsRendererInfo = fc_graphics_renderer_info();
result.vehicleThrustRatio = thrustHistory;
result.vehiclePosition = uavPositions;
result.vehicleVelocity = uavVelocities;
result.vehicleEulerRad = uavEulerHistory;
result.vehicleBodyRateRadS = uavBodyRateHistory;
result.vehicleCommandedThrustN = uavThrustCommandHistory;
result.vehicleCommandedTorqueNm = uavTorqueCommandHistory;
result.vehicleActualThrustN = uavActualThrustHistory;
result.vehicleActualTorqueNm = uavActualTorqueHistory;
result.vehicleAttitudeErrorRad = uavAttitudeErrorHistory;
result.vehicleDesiredEulerRad = uavDesiredEulerHistory;
result.vehicleRateErrorRadS = uavRateErrorHistory;
result.vehicleControllerIntegral = uavControllerIntegralHistory;
result.vehicleThrustSaturated = uavThrustSaturatedHistory;
result.vehicleControlMode = uavControlModeHistory;
result.vehicleSelfStabilizeActive = uavSelfStabilizeHistory;
result.vehiclePositionSetpoint = uavPositionSetpointHistory;
result.vehicleVelocitySetpoint = uavVelocitySetpointHistory;
result.vehicleAttitudeSetpoint = uavAttitudeSetpointHistory;
result.vehicleRateSetpoint = uavRateSetpointHistory;
result.vehicleSafetyLimited = uavSafetyLimitedHistory;
result.vehicleEmergencyHoldActive = uavEmergencyHoldHistory;
result.uavPosition = uavPositions;
result.uavVelocity = uavVelocities;
result.uavEulerRad = uavEulerHistory;
result.uavBodyRateRadS = uavBodyRateHistory;
result.uavCommandedThrustN = uavThrustCommandHistory;
result.uavCommandedTorqueNm = uavTorqueCommandHistory;
result.uavActualThrustN = uavActualThrustHistory;
result.uavActualTorqueNm = uavActualTorqueHistory;
result.uavAttitudeErrorRad = uavAttitudeErrorHistory;
result.uavDesiredEulerRad = uavDesiredEulerHistory;
result.uavRateErrorRadS = uavRateErrorHistory;
result.uavControllerIntegral = uavControllerIntegralHistory;
result.uavThrustSaturated = uavThrustSaturatedHistory;
result.uavControlMode = uavControlModeHistory;
result.uavSelfStabilizeActive = uavSelfStabilizeHistory;
result.uavPositionSetpoint = uavPositionSetpointHistory;
result.uavVelocitySetpoint = uavVelocitySetpointHistory;
result.uavAttitudeSetpoint = uavAttitudeSetpointHistory;
result.uavRateSetpoint = uavRateSetpointHistory;
result.uavSafetyLimited = uavSafetyLimitedHistory;
result.uavEmergencyHoldActive = uavEmergencyHoldHistory;
result.formationSpacingM = spacingHistory;
result.energyProxy = energyHistory;
result.sceneObstacles = sceneObstacles;
result.recentTrailDurationS = localRecentTrailDuration(scenario);
result.referenceCompleteTimeS = referenceCompleteTime;
result.terminalSettled = terminalSettled;
result.terminalSettleTimeS = terminalSettleTime;
result.terminalReason = terminalReason;
result.metrics = fc_evaluate_metrics(result, scenario);
end

function derivative = localCoupledDerivative(combinedState, scenario, currentTime, tStart, totalTime, noiseXY, actualCommands)
uavCount = scenario.vehicle.count;
[payloadState, uavStates] = localDecodeState(combinedState, uavCount);
payloadStruct = localPayloadStateStruct(payloadState);
[~, aux] = fc_payload_dynamics(payloadState, scenario, currentTime, currentTime - tStart, totalTime, noiseXY);
coupling = fc_compute_cable_forces(payloadStruct, uavStates, scenario);
coupling = localApplyPayloadTensionControl(coupling, aux, scenario);

payloadForce = sum(coupling.payloadForcesN, 1);
payloadVelocity = payloadState(4:6);
payloadDrag = localPayloadLinearDamping(scenario) .* payloadVelocity;
windAccel = [-0.06 * aux.wind(1), -0.06 * aux.wind(2), 0.0];
payloadAccel = payloadForce ./ scenario.payload.mass_kg + [0 0 -9.81] - payloadDrag + windAccel;
payloadEuler = payloadState(7:9);
payloadBodyRate = payloadState(10:12);
payloadMoment = sum(coupling.payloadMomentsNm, 1);
payloadInertia = localPayloadInertia(scenario);
payloadAngularDamping = localPayloadAngularDamping(scenario);
payloadAttKp = localControllerGain(scenario, 'payload_attitude_kp', [1.0, 1.0, 0.7]);
payloadAttKd = localControllerGain(scenario, 'payload_attitude_kd', [0.6, 0.6, 0.4]);
payloadBodyRateDot = payloadMoment ./ max(payloadInertia, eps) ...
    - payloadAngularDamping .* payloadBodyRate ...
    - payloadAttKp .* payloadEuler ...
    - payloadAttKd .* payloadBodyRate;
payloadEulerDot = localEulerRates(payloadEuler, payloadBodyRate);
payloadDerivative = [payloadVelocity, payloadAccel, payloadEulerDot, payloadBodyRateDot];

uavDerivative = zeros(size(uavStates));
for uavIndex = 1:uavCount
    uavDerivative(uavIndex, :) = fc_vehicle_dynamics( ...
        uavStates(uavIndex, :), ...
        actualCommands(uavIndex), ...
        scenario, ...
        coupling.uavForcesN(uavIndex, :) ...
    );
end

derivative = localEncodeState(payloadDerivative, uavDerivative);
end

function snapshot = localSnapshot(payloadState, uavStates, scenario, currentTime, tStart, totalTime, noiseXY, actualCommands, controllerIntegrals, dt)
payloadStruct = localPayloadStateStruct(payloadState);
[~, aux] = fc_payload_dynamics(payloadState, scenario, currentTime, currentTime - tStart, totalTime, noiseXY);
coupling = fc_compute_cable_forces(payloadStruct, uavStates, scenario);
coupling = localApplyPayloadTensionControl(coupling, aux, scenario);
if nargin < 9 || isempty(controllerIntegrals)
    controllerIntegrals = zeros(scenario.vehicle.count, 3);
end
if nargin < 10 || isempty(dt)
    dt = scenario.solver.dt_s;
end
commands = localUavCommands(payloadState, uavStates, scenario, currentTime, tStart, totalTime, noiseXY, coupling, controllerIntegrals, dt);
if nargin < 8 || isempty(actualCommands)
    actualCommands = commands;
end

thrustRatios = zeros(1, scenario.vehicle.count);
for uavIndex = 1:scenario.vehicle.count
    availableThrust = scenario.vehicle.max_total_thrust_n * localFaultScale(scenario.faults, currentTime, uavIndex);
    thrustRatios(uavIndex) = min(actualCommands(uavIndex).thrust_n / max(availableThrust, eps), 1.2);
end

snapshot = struct();
snapshot.aux = aux;
snapshot.coupling = coupling;
snapshot.commands = commands;
snapshot.actualCommands = actualCommands;
snapshot.thrustRatios = thrustRatios;
end

function commands = localUavCommands(payloadState, uavStates, scenario, currentTime, tStart, totalTime, noiseXY, coupling, controllerIntegrals, dt)
uavCount = scenario.vehicle.count;
anchors = localFeasibleFormationOffsets(scenario);
[~, aux] = fc_payload_dynamics(payloadState, scenario, currentTime, currentTime - tStart, totalTime, noiseXY);
commands = repmat(struct( ...
    'thrust_n', 0, ...
    'torque_nm', [0 0 0], ...
    'desired_euler_rad', [0 0 0], ...
    'attitude_error_rad', [0 0 0], ...
    'rate_error_rad_s', [0 0 0], ...
    'desired_accel_mps2', [0 0 0], ...
    'controller_integral', [0 0 0], ...
    'thrust_saturated', false, ...
    'controller_mode', '', ...
    'control_mode', '', ...
    'self_stabilize_active', false, ...
    'position_setpoint', [0 0 0], ...
    'velocity_setpoint', [0 0 0], ...
    'attitude_setpoint_rad', [0 0 0], ...
    'rate_setpoint_rad_s', [0 0 0], ...
    'safety_limited', false, ...
    'emergency_hold_active', false, ...
    'vehicle_index', 0), 1, uavCount);

for uavIndex = 1:uavCount
    target = struct();
    referencePosition = reshape(aux.reference.position, 1, []);
    payloadError = referencePosition - payloadState(1:3);
    leadGain = localControllerGain(scenario, 'load_position_lead_gain', [0.45 0.45 0.55]);
    leadLimit = localControllerGain(scenario, 'load_position_lead_limit_m', [1.2 1.2 0.9]);
    velocityFollowGain = localControllerScalarGain(scenario, 'load_velocity_follow_gain', 0.45);
    lead = leadGain .* payloadError;
    lead = max(-abs(leadLimit), min(abs(leadLimit), lead));
    preloadBias = [0 0 max(0.0, 0.06 * max(payloadError(3), 0))];
    % Anchor to reference (self-stabilized) or follow payload (legacy compat)
    selfStabilized = isfield(scenario.controller, 'self_stabilize_enabled') ...
        && scenario.controller.self_stabilize_enabled;
    if selfStabilized
        target.position_sp = referencePosition + anchors(uavIndex, :) + lead + preloadBias;
        refVel = reshape(aux.reference.velocity, 1, []);
        target.velocity_sp = refVel + velocityFollowGain .* (payloadState(4:6) - refVel);
        % Enforce cable length on setpoint
        attachmentWorld = coupling.attachmentWorldM(uavIndex, :);
        toSetpoint = target.position_sp - attachmentWorld;
        setpointDist = norm(toSetpoint);
        if setpointDist > scenario.cables.length_m
            target.position_sp = attachmentWorld + (toSetpoint ./ setpointDist) .* scenario.cables.length_m;
        end
    else
        target.position_sp = payloadState(1:3) + anchors(uavIndex, :) + lead + preloadBias;
        target.velocity_sp = payloadState(4:6) + velocityFollowGain .* (reshape(aux.reference.velocity, 1, []) - payloadState(4:6));
    end
    target.position_sp = localLimitTargetStep(target.position_sp, uavStates(uavIndex, 1:3), scenario, dt);
    target.position_sp = localApplySafetyTargetOffset(target.position_sp, payloadState, uavStates, scenario, uavIndex);
    target.position = target.position_sp;
    target.velocity = target.velocity_sp;
    if isfield(aux.reference, 'acceleration')
        target.feedforward_accel_sp = reshape(aux.reference.acceleration, 1, []);
    else
        target.feedforward_accel_sp = [0 0 0];
    end
    target.control_mode = 'load_transport';
    target.safety_context = localSafetyContext(payloadState, uavStates, scenario, uavIndex);
    target.yaw_sp = aux.reference.yaw;
    target.yaw = aux.reference.yaw;
    target.dt_s = dt;
    target.controller_integral = controllerIntegrals(uavIndex, :);
    uavState = localUavStateStruct(uavStates(uavIndex, :));
    command = fc_vehicle_controller(uavState, target, scenario, uavIndex, coupling.tensionsN(uavIndex));
    availableThrust = scenario.vehicle.max_total_thrust_n * localFaultScale(scenario.faults, currentTime, uavIndex);
    command.thrust_n = min(command.thrust_n, availableThrust);
    commands(uavIndex) = orderfields(command, commands(1));
end
end

function value = localControllerGain(scenario, fieldName, defaultValue)
value = defaultValue;
if isfield(scenario, 'controller') && isfield(scenario.controller, 'gains') && ...
        isfield(scenario.controller.gains, fieldName)
    value = reshape(scenario.controller.gains.(fieldName), 1, []);
end
end

function value = localControllerScalarGain(scenario, fieldName, defaultValue)
value = defaultValue;
if isfield(scenario, 'controller') && isfield(scenario.controller, 'gains') && ...
        isfield(scenario.controller.gains, fieldName)
    value = scenario.controller.gains.(fieldName);
end
value = double(value);
end

function targetPosition = localLimitTargetStep(targetPosition, currentPosition, scenario, dt)
maxVelocity = localVehicleDynamicsField(scenario, 'max_velocity_mps', inf);
if ~isfinite(maxVelocity) || maxVelocity <= 0 || dt <= 0
    return;
end
delta = targetPosition - currentPosition;
maxStep = maxVelocity * dt * 1.8;
distance = norm(delta);
if distance > maxStep && distance > 1e-9
    targetPosition = currentPosition + delta ./ distance .* maxStep;
end
end

function targetPosition = localApplySafetyTargetOffset(targetPosition, payloadState, uavStates, scenario, uavIndex)
currentPosition = uavStates(uavIndex, 1:3);
payloadPosition = payloadState(1:3);
minUavSeparation = localVehicleDynamicsField(scenario, 'min_uav_separation_m', localDefaultMinUavSeparation(scenario));
minPayloadClearance = localVehicleDynamicsField(scenario, 'min_payload_clearance_m', 0.65);

repulsion = [0 0 0];
for otherIndex = 1:size(uavStates, 1)
    if otherIndex == uavIndex
        continue;
    end
    delta = currentPosition - uavStates(otherIndex, 1:3);
    distance = norm(delta);
    if distance < minUavSeparation && distance > 1e-9
        repulsion = repulsion + (minUavSeparation - distance) .* delta ./ distance;
    end
end

payloadDelta = currentPosition - payloadPosition;
payloadDistance = norm(payloadDelta);
if payloadDistance < minPayloadClearance && payloadDistance > 1e-9
    repulsion = repulsion + 1.4 .* (minPayloadClearance - payloadDistance) .* payloadDelta ./ payloadDistance;
end

targetPosition = targetPosition + 0.35 .* repulsion;
targetPosition(3) = max(targetPosition(3), payloadPosition(3) + minPayloadClearance);
end

function safety = localSafetyContext(payloadState, uavStates, scenario, uavIndex)
minUavSeparation = localVehicleDynamicsField(scenario, 'min_uav_separation_m', localDefaultMinUavSeparation(scenario));
minPayloadClearance = localVehicleDynamicsField(scenario, 'min_payload_clearance_m', 0.65);
payloadPosition = payloadState(1:3);
currentPosition = uavStates(uavIndex, 1:3);

otherDistances = inf(1, max(size(uavStates, 1) - 1, 1));
writeIndex = 1;
for otherIndex = 1:size(uavStates, 1)
    if otherIndex == uavIndex
        continue;
    end
    otherDistances(writeIndex) = norm(currentPosition - uavStates(otherIndex, 1:3));
    writeIndex = writeIndex + 1;
end

payloadClearance = norm(currentPosition - payloadPosition);
safety = struct();
safety.min_uav_distance_m = min(otherDistances);
safety.min_payload_clearance_m = payloadClearance;
safety.safety_limited = safety.min_uav_distance_m < minUavSeparation || payloadClearance < minPayloadClearance;
safety.force_emergency = false;
end

function actualCommands = localInitialActuatorCommands(scenario, uavCount)
hoverThrust = scenario.vehicle.mass_kg * 9.81 + scenario.payload.mass_kg * 9.81 / max(uavCount, 1);
hoverThrust = min(scenario.vehicle.max_total_thrust_n, hoverThrust);
actualCommands = repmat(struct('thrust_n', hoverThrust, 'torque_nm', [0 0 0]), 1, uavCount);
end

function actualCommands = localApplyActuatorCommands(previousCommands, desiredCommands, dt, scenario)
timeConstant = 0.0;
if isfield(scenario.vehicle, 'actuator_time_constant_s')
    timeConstant = scenario.vehicle.actuator_time_constant_s;
end
actualCommands = previousCommands;
for uavIndex = 1:numel(previousCommands)
    actual = fc_apply_actuator_lag(previousCommands(uavIndex), desiredCommands(uavIndex), dt, timeConstant);
    actual.thrust_n = max(0.0, min(scenario.vehicle.max_total_thrust_n, actual.thrust_n));
    actual.torque_nm = max(-reshape(scenario.vehicle.max_body_torque_nm, 1, []), ...
        min(reshape(scenario.vehicle.max_body_torque_nm, 1, []), actual.torque_nm));
    actualCommands(uavIndex) = actual;
end
end

function coupling = localApplyPayloadTensionControl(coupling, aux, scenario)
desiredCableForce = scenario.payload.mass_kg .* reshape(aux.controlAccel, 1, []);

% Feasibility pre-check: clip lateral demand if geometry cannot deliver
directions = coupling.directions;
maxTension = scenario.cables.max_tension_n;
minTension = scenario.cables.min_tension_n;
verticalDirections = max(directions(:, 3), 0.12);
maxLateralProjection = vecnorm(directions(:, 1:2), 2, 2);
maxLateralForce = sum((maxTension - minTension) .* maxLateralProjection);
actualLateralForce = norm(desiredCableForce(1:2));
if maxLateralForce > 1e-6
    limitRatio = actualLateralForce / max(maxLateralForce, eps);
    if limitRatio > 0.85
        smoothScale = 1.0 ./ (1.0 + 0.15 * max(0, (limitRatio - 0.85) / 0.65));
        desiredCableForce(1:2) = desiredCableForce(1:2) * smoothScale;
    end
end

activeTensions = localAllocateVectorTensions(desiredCableForce, directions, scenario);
coupling.tensionsN = activeTensions;
coupling.payloadForcesN = coupling.tensionsN(:) .* directions;
coupling.uavForcesN = -coupling.payloadForcesN;

% Attitude moment compensation via tension bias (only for self-stabilized 6-DOF)
selfStabilized = isfield(scenario.controller, 'self_stabilize_enabled') ...
    && scenario.controller.self_stabilize_enabled;
if selfStabilized && isfield(coupling, 'attachmentVectorsWorldM') && ~isempty(coupling.attachmentVectorsWorldM) ...
        && isfield(aux, 'payloadEuler') && isfield(aux, 'payloadBodyRate')
    currentTorque = zeros(1, 3);
    for idx = 1:size(coupling.payloadForcesN, 1)
        currentTorque = currentTorque + cross(coupling.attachmentVectorsWorldM(idx, :), ...
            coupling.payloadForcesN(idx, :));
    end

    attKp = localControllerGain(scenario, 'payload_attitude_kp', [1.0, 1.0, 0.7]);
    attKd = localControllerGain(scenario, 'payload_attitude_kd', [0.6, 0.6, 0.4]);
    payloadEuler = reshape(aux.payloadEuler, 1, []);
    payloadBodyRate = reshape(aux.payloadBodyRate, 1, []);

    desiredMoment = -(attKp .* payloadEuler + attKd .* payloadBodyRate);
    momentResidual = desiredMoment - currentTorque;
    if norm(momentResidual(1:2)) > 0.01
        momentScale = min(1.0, norm(momentResidual(1:2)) / max(norm(currentTorque(1:2)), 0.01));
        uavCount = size(activeTensions, 2);
        if uavCount >= 4
            pitchBias = momentResidual(2) * momentScale * 0.05;
            activeTensions(1) = max(minTension, min(maxTension, activeTensions(1) + pitchBias));
            activeTensions(2) = max(minTension, min(maxTension, activeTensions(2) + pitchBias));
            activeTensions(3) = max(minTension, min(maxTension, activeTensions(3) - pitchBias));
            activeTensions(4) = max(minTension, min(maxTension, activeTensions(4) - pitchBias));
            rollBias = momentResidual(1) * momentScale * 0.05;
            activeTensions(1) = max(minTension, min(maxTension, activeTensions(1) + rollBias));
            activeTensions(3) = max(minTension, min(maxTension, activeTensions(3) + rollBias));
            activeTensions(2) = max(minTension, min(maxTension, activeTensions(2) - rollBias));
            activeTensions(4) = max(minTension, min(maxTension, activeTensions(4) - rollBias));
        end
    end

    coupling.tensionsN = activeTensions;
    coupling.payloadForcesN = coupling.tensionsN(:) .* directions;
    coupling.uavForcesN = -coupling.payloadForcesN;
    coupling.payloadMomentsNm = zeros(size(coupling.payloadForcesN));
    for idx = 1:size(coupling.payloadForcesN, 1)
        coupling.payloadMomentsNm(idx, :) = cross(coupling.attachmentVectorsWorldM(idx, :), ...
            coupling.payloadForcesN(idx, :));
    end
end

coupling.tensionForceResidualN = norm(desiredCableForce(1:2) - ...
    sum(activeTensions(:) .* directions(:, 1:2), 1));
end

function tensions = localAllocateVectorTensions(desiredForce, directions, scenario)
minTension = scenario.cables.min_tension_n;
maxTension = scenario.cables.max_tension_n;
uavCount = scenario.vehicle.count;
directions = double(directions);
verticalDirections = max(directions(:, 3), 0.12);
desiredVerticalForce = max(0.0, desiredForce(3));
baseTension = desiredVerticalForce ./ max(sum(verticalDirections), eps);
tensions = repmat(baseTension, 1, uavCount);
tensions = max(minTension, min(maxTension, tensions));

for iteration = 1:5
    currentForce = sum(tensions(:) .* directions, 1);
    residual = reshape(desiredForce, 1, []) - currentForce;
    if norm(residual(1:2)) < 1e-6
        break;
    end
    free = tensions > minTension + 1e-9 & tensions < maxTension - 1e-9;
    if ~any(free)
        break;
    end
    correctionMatrix = [
        directions(free, 1)'
        directions(free, 2)'
        directions(free, 3)'
    ];
    correctionTarget = [residual(1); residual(2); 0.0];
    correction = correctionMatrix \ correctionTarget;
    tensions(free) = tensions(free) + reshape(correction, 1, []);
    tensions = max(minTension, min(maxTension, tensions));
end
end

function swingAccel = localSwingAcceleration(payloadState, payloadAccel, aux, scenario)
swingAngle = payloadState(7);
swingRate = payloadState(8);
antiSwingMode = char(string(scenario.controller.anti_swing_mode));
if strcmp(antiSwingMode, 'none')
    swingStiffness = 1.2;
    swingDamping = 0.12 + scenario.cables.damping_gain;
else
    swingStiffness = 2.0;
    swingDamping = 0.35 + scenario.cables.damping_gain;
end
lateralDrive = 0.12 * payloadAccel(1) + 0.04 * aux.wind(1);
swingAccel = -swingStiffness * swingAngle - swingDamping * swingRate + lateralDrive;
end

function payloadStruct = localPayloadStateStruct(payloadState)
payloadStruct = struct();
payloadStruct.position = payloadState(1:3);
payloadStruct.velocity = payloadState(4:6);
if numel(payloadState) >= 12
    payloadStruct.euler = payloadState(7:9);
    payloadStruct.bodyRate = payloadState(10:12);
else
    payloadStruct.euler = [0 0 0];
    payloadStruct.bodyRate = [0 0 0];
end
end

function uavState = localUavStateStruct(row)
uavState = struct();
uavState.position = row(1:3);
uavState.velocity = row(4:6);
uavState.euler = row(7:9);
uavState.bodyRate = row(10:12);
end

function [payloadState, uavStates] = localDecodeState(combinedState, uavCount)
payloadState = reshape(combinedState(1:12), 1, []);
uavRaw = combinedState(13:end);
uavStates = reshape(uavRaw, 12, uavCount)';
end

function combinedState = localEncodeState(payloadState, uavStates)
combinedState = [reshape(payloadState, 1, []), reshape(uavStates', 1, [])];
end

function [payloadState, uavStates] = localClampState(payloadState, uavStates, scenario)
if payloadState(3) < 0
    payloadState(3) = 0;
    if payloadState(6) < 0
        payloadState(6) = 0;
    end
end
payloadState(7:9) = localWrapPayloadEuler(payloadState(7:9));
payloadState(10:12) = localClampPayloadBodyRate(payloadState(10:12), scenario);
uavStates = localConstrainCableLengths(payloadState, uavStates, scenario);
uavStates = localEnforceSafetySeparation(payloadState, uavStates, scenario);
uavStates = localConstrainCableLengths(payloadState, uavStates, scenario);
for uavIndex = 1:size(uavStates, 1)
    uavStates(uavIndex, 7:9) = localClampEuler(uavStates(uavIndex, 7:9), scenario);
    uavStates(uavIndex, 10:12) = localClampBodyRate(uavStates(uavIndex, 10:12), scenario);
end
end

function uavStates = localConstrainCableLengths(payloadState, uavStates, scenario)
attachmentWorld = localPayloadAttachmentWorld(scenario, payloadState);
cableLength = scenario.cables.length_m;
payloadVelocity = payloadState(4:6);
for uavIndex = 1:size(uavStates, 1)
    attachment = attachmentWorld(uavIndex, :);
    cableVector = uavStates(uavIndex, 1:3) - attachment;
    distance = norm(cableVector);
    if distance <= cableLength || distance < 1e-9
        continue;
    end
    direction = cableVector ./ distance;
    uavStates(uavIndex, 1:3) = attachment + direction .* cableLength;
    attachmentVelocity = payloadVelocity + cross(payloadState(10:12), attachment - payloadState(1:3));
    relativeVelocity = uavStates(uavIndex, 4:6) - attachmentVelocity;
    radialSpeed = dot(relativeVelocity, direction);
    if radialSpeed > 0
        uavStates(uavIndex, 4:6) = uavStates(uavIndex, 4:6) - radialSpeed .* direction;
    end
end
end

function uavStates = localEnforceSafetySeparation(payloadState, uavStates, scenario)
minUavSeparation = localVehicleDynamicsField(scenario, 'min_uav_separation_m', localDefaultMinUavSeparation(scenario));
minPayloadClearance = localVehicleDynamicsField(scenario, 'min_payload_clearance_m', 0.65);
payloadPosition = payloadState(1:3);
anchors = localFeasibleFormationOffsets(scenario);

for pass = 1:3
    for first = 1:size(uavStates, 1)
        for second = first + 1:size(uavStates, 1)
            delta = uavStates(first, 1:3) - uavStates(second, 1:3);
            distance = norm(delta);
            if distance < 1e-9
                delta = anchors(first, :) - anchors(second, :);
                distance = max(norm(delta), 1e-9);
            end
            if distance < minUavSeparation
                direction = delta ./ distance;
                correction = 0.5 .* (minUavSeparation - distance) .* direction;
                uavStates(first, 1:3) = uavStates(first, 1:3) + correction;
                uavStates(second, 1:3) = uavStates(second, 1:3) - correction;
                radialVelocity = dot(uavStates(first, 4:6) - uavStates(second, 4:6), direction);
                if radialVelocity < 0
                    velocityCorrection = 0.5 .* radialVelocity .* direction;
                    uavStates(first, 4:6) = uavStates(first, 4:6) - velocityCorrection;
                    uavStates(second, 4:6) = uavStates(second, 4:6) + velocityCorrection;
                end
            end
        end
    end

    for uavIndex = 1:size(uavStates, 1)
        delta = uavStates(uavIndex, 1:3) - payloadPosition;
        distance = norm(delta);
        if distance < 1e-9
            delta = anchors(uavIndex, :);
            distance = max(norm(delta), 1e-9);
        end
        if distance < minPayloadClearance
            direction = delta ./ distance;
            uavStates(uavIndex, 1:3) = payloadPosition + direction .* minPayloadClearance;
        end
    end
end
end

function anchors = localFormationAnchors(scenario)
anchors = scenario.formation.anchors_body_m;
if iscell(anchors)
    anchors = cell2mat(anchors);
end
end

function offsets = localFeasibleFormationOffsets(scenario)
anchors = localFormationAnchors(scenario);
attachPoints = localPayloadAttachPoints(scenario);
cableLength = scenario.cables.length_m;
offsets = anchors;
for index = 1:size(anchors, 1)
    fromAttachment = anchors(index, :) - attachPoints(index, :);
    distance = norm(fromAttachment);
    if distance > cableLength && distance > 1e-9
        offsets(index, :) = attachPoints(index, :) + fromAttachment ./ distance .* cableLength;
    end
end
end

function attachPoints = localPayloadAttachPoints(scenario)
attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end
end

function attachmentWorld = localPayloadAttachmentWorld(scenario, payloadState)
attachPoints = localPayloadAttachPoints(scenario);
rotation = localRotationMatrix(payloadState(7:9));
centerOfMassBody = [0 0 0];
if isfield(scenario.payload, 'center_of_mass_body_m')
    centerOfMassBody = reshape(scenario.payload.center_of_mass_body_m, 1, []);
end
attachmentWorld = zeros(size(attachPoints));
for index = 1:size(attachPoints, 1)
    attachmentWorld(index, :) = payloadState(1:3) + (rotation * (attachPoints(index, :) - centerOfMassBody)')';
end
end

function inertia = localPayloadInertia(scenario)
if isfield(scenario.payload, 'inertia_kgm2')
    inertia = reshape(scenario.payload.inertia_kgm2, 1, []);
    return;
end
mass = scenario.payload.mass_kg;
sizeM = [1 1 1];
if isfield(scenario.payload, 'size_m')
    sizeM = reshape(scenario.payload.size_m, 1, []);
else
    attachPoints = localPayloadAttachPoints(scenario);
    span = max(attachPoints, [], 1) - min(attachPoints, [], 1);
    sizeM = max(span, [0.5 0.5 0.3]);
end
inertia = mass / 12 .* [
    sizeM(2)^2 + sizeM(3)^2
    sizeM(1)^2 + sizeM(3)^2
    sizeM(1)^2 + sizeM(2)^2
];
end

function damping = localPayloadAngularDamping(scenario)
damping = [0.18 0.18 0.12];
if isfield(scenario.payload, 'angular_damping')
    value = scenario.payload.angular_damping;
    if isscalar(value)
        damping = [value value value];
    else
        damping = reshape(value, 1, []);
    end
end
end

function damping = localPayloadLinearDamping(scenario)
damping = [0.08 0.08 0.08];
if isfield(scenario.payload, 'linear_damping')
    value = scenario.payload.linear_damping;
    if isscalar(value)
        damping = [value value value];
    else
        damping = reshape(value, 1, []);
    end
end
end

function euler = localWrapPayloadEuler(euler)
euler = reshape(euler, 1, []);
euler(3) = mod(euler(3) + pi, 2 * pi) - pi;
end

function bodyRate = localClampPayloadBodyRate(bodyRate, scenario)
limit = [1.2 1.2 0.8];
if isfield(scenario.payload, 'max_body_rate_rads')
    limit = reshape(scenario.payload.max_body_rate_rads, 1, []);
end
bodyRate = max(-limit, min(limit, reshape(bodyRate, 1, [])));
end

function eulerRates = localEulerRates(euler, bodyRate)
roll = euler(1);
pitch = max(-pi / 2 + 1e-4, min(pi / 2 - 1e-4, euler(2)));
p = bodyRate(1);
q = bodyRate(2);
r = bodyRate(3);
eulerRates = [
    p + sin(roll) * tan(pitch) * q + cos(roll) * tan(pitch) * r, ...
    cos(roll) * q - sin(roll) * r, ...
    sin(roll) / cos(pitch) * q + cos(roll) / cos(pitch) * r
];
end

function duration = localRecentTrailDuration(scenario)
duration = 2.0;
if isfield(scenario, 'outputs') && isfield(scenario.outputs, 'recent_trail_duration_s')
    duration = scenario.outputs.recent_trail_duration_s;
end
duration = max(0, duration);
end

function [simulationEndTime, terminalConfig] = localSimulationEndTime(scenario, tStart, tEnd, referenceCompleteTime)
terminalConfig = struct();
terminalConfig.enabled = false;
terminalConfig.position_tolerance_m = 0.35;
terminalConfig.speed_tolerance_mps = 0.20;
terminalConfig.attitude_tolerance_rad = 6 * pi / 180;
terminalConfig.hold_s = 1.5;

if isfield(scenario.solver, 'terminal_position_tolerance_m')
    terminalConfig.position_tolerance_m = scenario.solver.terminal_position_tolerance_m;
end
if isfield(scenario.solver, 'terminal_speed_tolerance_mps')
    terminalConfig.speed_tolerance_mps = scenario.solver.terminal_speed_tolerance_mps;
end
if isfield(scenario.solver, 'terminal_attitude_tolerance_rad')
    terminalConfig.attitude_tolerance_rad = scenario.solver.terminal_attitude_tolerance_rad;
end
if isfield(scenario.solver, 'terminal_hold_s')
    terminalConfig.hold_s = scenario.solver.terminal_hold_s;
end

stopCondition = 'fixed_time';
if isfield(scenario.solver, 'stop_condition')
    stopCondition = lower(char(string(scenario.solver.stop_condition)));
end
terminalConfig.enabled = strcmp(stopCondition, 'payload_settled_at_final');

if terminalConfig.enabled
    defaultMaxElapsed = max(1.8 * referenceCompleteTime, (tEnd - tStart) + 10.0);
    simulationEndTime = tStart + defaultMaxElapsed;
    if isfield(scenario.solver, 'max_t_end_s')
        simulationEndTime = scenario.solver.max_t_end_s;
    end
    simulationEndTime = max(simulationEndTime, tStart);
else
    simulationEndTime = tEnd;
end
end

function [holdElapsed, settled] = localTerminalStatus(payloadState, currentTime, tStart, scenario, terminalConfig, holdElapsed, dt)
settled = false;
if ~terminalConfig.enabled
    return;
end
elapsedTime = currentTime - tStart;
if elapsedTime < scenario.reference.total_duration_s
    holdElapsed = 0.0;
    return;
end

waypoints = scenario.reference.waypoints;
if iscell(waypoints)
    waypoints = cell2mat(waypoints);
end
finalPosition = reshape(waypoints(end, :), 1, []);
positionError = norm(payloadState(1:3) - finalPosition);
payloadSpeed = norm(payloadState(4:6));
payloadAttitude = norm(payloadState(7:8));

isInside = positionError <= terminalConfig.position_tolerance_m && ...
    payloadSpeed <= terminalConfig.speed_tolerance_mps && ...
    payloadAttitude <= terminalConfig.attitude_tolerance_rad;
if isInside
    holdElapsed = holdElapsed + dt;
else
    holdElapsed = 0.0;
end
settled = holdElapsed >= terminalConfig.hold_s;
end

function value = localVehicleDynamicsField(scenario, fieldName, defaultValue)
value = defaultValue;
if isfield(scenario.vehicle, 'dynamics') && isfield(scenario.vehicle.dynamics, fieldName)
    value = scenario.vehicle.dynamics.(fieldName);
end
end

function rotation = localRotationMatrix(euler)
roll = euler(1);
pitch = euler(2);
yaw = euler(3);
cr = cos(roll); sr = sin(roll);
cp = cos(pitch); sp = sin(pitch);
cy = cos(yaw); sy = sin(yaw);
rotation = [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr
    -sp, cp * sr, cp * cr
];
end

function value = localDefaultMinUavSeparation(scenario)
value = 1.1;
if isfield(scenario.vehicle, 'preset')
    preset = lower(char(string(scenario.vehicle.preset)));
    if contains(preset, 'fc200')
        value = 2.0;
    elseif contains(preset, 'fc100')
        value = 1.5;
    end
end
end

function euler = localClampEuler(euler, scenario)
maxTilt = pi / 3;
if isfield(scenario.vehicle, 'dynamics') && isfield(scenario.vehicle.dynamics, 'max_tilt_rad')
    maxTilt = scenario.vehicle.dynamics.max_tilt_rad;
end
euler(1:2) = max(-maxTilt, min(maxTilt, euler(1:2)));
euler(3) = mod(euler(3) + pi, 2 * pi) - pi;
end

function bodyRate = localClampBodyRate(bodyRate, scenario)
maxRate = [3 3 2];
if isfield(scenario.vehicle, 'dynamics') && isfield(scenario.vehicle.dynamics, 'max_body_rate_rads')
    maxRate = reshape(scenario.vehicle.dynamics.max_body_rate_rads, 1, []);
end
bodyRate = max(-maxRate, min(maxRate, bodyRate));
end

function scale = localFaultScale(faultCfg, currentTime, uavIndex)
scale = 1.0;
if ~isfield(faultCfg, 'enabled') || ~faultCfg.enabled
    return;
end

events = faultCfg.events;
if iscell(events)
    events = [events{:}];
end

for idx = 1:numel(events)
    event = events(idx);
    if event.vehicle_index == uavIndex && event.t_start_s <= currentTime && currentTime <= event.t_end_s
        if strcmp(event.type, 'thrust_derate')
            scale = scale * event.scale;
        end
    end
end
end
