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
baseSpacing = localMaxPairwiseDistance(anchors);

timeAxis = (tStart:dt:simulationEndTime)';
sampleCount = numel(timeAxis);

payloadPositions = zeros(sampleCount, 3);
referencePositions = zeros(sampleCount, 3);
payloadEulerHistory = zeros(sampleCount, 3);
payloadEulerPreLimitHistory = zeros(sampleCount, 3);
payloadBodyRateHistory = zeros(sampleCount, 3);
payloadAttitudeLimitActiveHistory = false(sampleCount, 1);
referenceYawHistory = zeros(sampleCount, 1);
missionPhaseHistory = strings(sampleCount, 1);
swingHistory = zeros(sampleCount, 1);
tensionHistory = zeros(sampleCount, uavCount);
cableLengthHistory = zeros(sampleCount, uavCount);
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
uavCompensatedAccelHistory = zeros(sampleCount, uavCount, 3);
uavCableForceHistory = zeros(sampleCount, uavCount, 3);
uavCableForceFeedforwardHistory = zeros(sampleCount, uavCount, 3);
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
cableFeedforwardStates = zeros(uavCount, 3);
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
    clampDiagnostics = localPayloadClampDiagnostics(payloadState(7:9), scenario);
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
        missionPhase = localMissionPhase(scenario, subTime - tStart);
        [payloadState, uavStates, clampDiagnostics] = localClampState(payloadState, uavStates, scenario, missionPhase);
        combinedState = localEncodeState(payloadState, uavStates);
        subSnapshot = localSnapshot( ...
            payloadState, uavStates, scenario, subTime, tStart, totalTime, noiseXY, actualCommands, ...
            controllerIntegrals, cableFeedforwardStates, subDt);
        controllerIntegrals = reshape([subSnapshot.commands.controller_integral], 3, [])';
        cableFeedforwardStates = reshape([subSnapshot.commands.cable_force_feedforward_n], 3, [])';
        actualCommands = localApplyActuatorCommands(actualCommands, subSnapshot.commands, subDt, scenario);
    end

    snapshot = localSnapshot( ...
        payloadState, uavStates, scenario, currentTime, tStart, totalTime, noiseXY, actualCommands, ...
        controllerIntegrals, cableFeedforwardStates, 0.0);

    payloadPositions(sampleIndex, :) = payloadState(1:3);
    referencePositions(sampleIndex, :) = reshape(snapshot.aux.reference.position, 1, []);
    payloadEulerHistory(sampleIndex, :) = payloadState(7:9);
    payloadEulerPreLimitHistory(sampleIndex, :) = clampDiagnostics.payloadEulerPreLimitRad;
    payloadBodyRateHistory(sampleIndex, :) = payloadState(10:12);
    payloadAttitudeLimitActiveHistory(sampleIndex) = clampDiagnostics.payloadAttitudeLimitActive;
    referenceYawHistory(sampleIndex) = snapshot.aux.reference.yaw;
    missionPhaseHistory(sampleIndex) = snapshot.missionPhase;
    swingHistory(sampleIndex) = norm(localWrapAngle(payloadState(7:8)));
    tensionHistory(sampleIndex, :) = snapshot.coupling.tensionsN;
    cableLengthHistory(sampleIndex, :) = snapshot.coupling.lengthsM;
    thrustHistory(sampleIndex, :) = snapshot.thrustRatios;
    tensionResidualHistory(sampleIndex) = snapshot.coupling.tensionForceResidualN;
    spacingHistory(sampleIndex) = localMaxPairwiseDistance(uavStates(:, 1:3));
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
    uavCompensatedAccelHistory(sampleIndex, :, :) = reshape([snapshot.commands.compensated_accel_mps2], 3, [])';
    uavCableForceHistory(sampleIndex, :, :) = snapshot.coupling.uavForcesN;
    uavCableForceFeedforwardHistory(sampleIndex, :, :) = reshape([snapshot.commands.cable_force_feedforward_n], 3, [])';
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
        payloadState, uavStates, currentTime, tStart, scenario, terminalConfig, terminalHoldElapsed, dt);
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
payloadEulerPreLimitHistory = payloadEulerPreLimitHistory(1:finalSampleIndex, :);
payloadBodyRateHistory = payloadBodyRateHistory(1:finalSampleIndex, :);
payloadAttitudeLimitActiveHistory = payloadAttitudeLimitActiveHistory(1:finalSampleIndex, :);
referenceYawHistory = referenceYawHistory(1:finalSampleIndex, :);
missionPhaseHistory = missionPhaseHistory(1:finalSampleIndex, :);
swingHistory = swingHistory(1:finalSampleIndex, :);
tensionHistory = tensionHistory(1:finalSampleIndex, :);
cableLengthHistory = cableLengthHistory(1:finalSampleIndex, :);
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
uavCompensatedAccelHistory = uavCompensatedAccelHistory(1:finalSampleIndex, :, :);
uavCableForceHistory = uavCableForceHistory(1:finalSampleIndex, :, :);
uavCableForceFeedforwardHistory = uavCableForceFeedforwardHistory(1:finalSampleIndex, :, :);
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
result.payloadEulerPreLimitRad = payloadEulerPreLimitHistory;
result.payloadBodyRateRadS = payloadBodyRateHistory;
result.payloadAttitudeLimitActive = payloadAttitudeLimitActiveHistory;
result.referenceYawRad = referenceYawHistory;
result.missionPhase = missionPhaseHistory;
result.desiredPosition = referencePositions;
result.referencePosition = referencePositions;
result.swingAngleRad = swingHistory;
result.tensions = tensionHistory;
result.cableLengthsM = cableLengthHistory;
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
result.uavCompensatedAccelMps2 = uavCompensatedAccelHistory;
result.uavCableForceN = uavCableForceHistory;
result.uavCableForceFeedforwardN = uavCableForceFeedforwardHistory;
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
missionPhase = localMissionPhase(scenario, currentTime - tStart);
coupling = fc_compute_cable_forces(payloadStruct, uavStates, scenario);
if localSlackLandingCableReleased(scenario, missionPhase, payloadState)
    coupling = localReleaseCableTensions(coupling);
elseif ~localUavFormationPhysicsEnabled(scenario)
    coupling = localApplyPayloadTensionControl(coupling, aux, scenario);
end

payloadForce = sum(coupling.payloadForcesN, 1);
payloadVelocity = payloadState(4:6);
payloadDrag = localPayloadLinearDamping(scenario) .* payloadVelocity;
windAccel = [-0.06 * aux.wind(1), -0.06 * aux.wind(2), 0.0];
payloadEuler = localWrapPayloadEuler(payloadState(7:9));
payloadAttitudeError = localPayloadAttitudeError(payloadEuler, aux, scenario);
payloadBodyRate = payloadState(10:12);
payloadMoment = sum(coupling.payloadMomentsNm, 1);
payloadInertia = localPayloadInertia(scenario);
payloadAngularDamping = localPayloadAngularDamping(scenario);
payloadAttKp = localControllerGain(scenario, 'payload_attitude_kp', [1.0, 1.0, 0.7]);
payloadAttKd = localControllerGain(scenario, 'payload_attitude_kd', [0.6, 0.6, 0.4]);
[payloadSoftLimitAccel, ~] = localPayloadSoftLimitBodyRateAccel(payloadEuler, payloadBodyRate, scenario);
payloadAccel = payloadForce ./ scenario.payload.mass_kg + [0 0 -9.81] - payloadDrag + windAccel;
payloadBodyRateDot = payloadMoment ./ max(payloadInertia, eps) - payloadAngularDamping .* payloadBodyRate + payloadSoftLimitAccel;
if ~localUseCableWrenchPayloadAttitudeControl(scenario)
    payloadBodyRateDot = payloadBodyRateDot ...
        - payloadAttKp .* payloadAttitudeError ...
        - payloadAttKd .* payloadBodyRate;
end
payloadEulerDot = localEulerRates(payloadEuler, payloadBodyRate);
payloadDerivative = [payloadVelocity, payloadAccel, payloadEulerDot, payloadBodyRateDot];

uavDerivative = zeros(size(uavStates));
for uavIndex = 1:uavCount
    if localUavFormationPhysicsEnabled(scenario)
        uavDerivative(uavIndex, :) = localSelfStabilizedUavDerivative( ...
            uavStates(uavIndex, :), actualCommands(uavIndex), scenario);
    else
        uavDerivative(uavIndex, :) = fc_vehicle_dynamics( ...
            uavStates(uavIndex, :), ...
            actualCommands(uavIndex), ...
            scenario, ...
            coupling.uavForcesN(uavIndex, :) ...
        );
    end
end

derivative = localEncodeState(payloadDerivative, uavDerivative);
end

function snapshot = localSnapshot(payloadState, uavStates, scenario, currentTime, tStart, totalTime, noiseXY, actualCommands, controllerIntegrals, cableFeedforwardStates, dt)
payloadStruct = localPayloadStateStruct(payloadState);
[~, aux] = fc_payload_dynamics(payloadState, scenario, currentTime, currentTime - tStart, totalTime, noiseXY);
missionPhase = localMissionPhase(scenario, currentTime - tStart);
coupling = fc_compute_cable_forces(payloadStruct, uavStates, scenario);
if localSlackLandingCableReleased(scenario, missionPhase, payloadState)
    coupling = localReleaseCableTensions(coupling);
elseif ~localUavFormationPhysicsEnabled(scenario)
    coupling = localApplyPayloadTensionControl(coupling, aux, scenario);
end
if nargin < 9 || isempty(controllerIntegrals)
    controllerIntegrals = zeros(scenario.vehicle.count, 3);
end
if nargin < 10 || isempty(cableFeedforwardStates)
    cableFeedforwardStates = zeros(scenario.vehicle.count, 3);
end
if nargin < 11 || isempty(dt)
    dt = scenario.solver.dt_s;
end
commands = localUavCommands(payloadState, uavStates, scenario, currentTime, tStart, totalTime, noiseXY, coupling, controllerIntegrals, cableFeedforwardStates, dt);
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
snapshot.missionPhase = missionPhase;
end

function commands = localUavCommands(payloadState, uavStates, scenario, currentTime, tStart, totalTime, noiseXY, coupling, controllerIntegrals, cableFeedforwardStates, dt)
uavCount = scenario.vehicle.count;
[~, aux] = fc_payload_dynamics(payloadState, scenario, currentTime, currentTime - tStart, totalTime, noiseXY);
formationYaw = localFormationCommandYaw(scenario, payloadState, aux.reference.yaw);
anchors = localFeasibleFormationOffsets(scenario, formationYaw);
transportLead = localTransportLeanOffset(payloadState, aux, scenario);
missionPhase = localMissionPhase(scenario, currentTime - tStart);
slackLandingActive = localSlackLandingCableReleased(scenario, missionPhase, payloadState);
uavFormationPhysics = localUavFormationPhysicsEnabled(scenario);
uavLandingPositions = localUavLandingPositions(scenario);
commands = repmat(struct( ...
    'thrust_n', 0, ...
    'torque_nm', [0 0 0], ...
    'desired_euler_rad', [0 0 0], ...
    'attitude_error_rad', [0 0 0], ...
    'rate_error_rad_s', [0 0 0], ...
    'desired_accel_mps2', [0 0 0], ...
    'compensated_accel_mps2', [0 0 0], ...
    'cable_force_feedforward_n', [0 0 0], ...
    'raw_cable_force_feedforward_n', [0 0 0], ...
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
    if slackLandingActive
        target.position_sp = uavLandingPositions(uavIndex, :);
        if localLandInPlaceAfterRelease(scenario)
            target.position_sp(1:2) = uavStates(uavIndex, 1:2);
            target.position_sp = localLimitTargetStep(target.position_sp, uavStates(uavIndex, 1:3), scenario, dt);
        else
            horizontalError = norm(target.position_sp(1:2) - uavStates(uavIndex, 1:2));
            approachTolerance = localLandingField(scenario, 'uav_approach_tolerance_m', 0.25);
            if horizontalError > approachTolerance
                target.position_sp(3) = max([target.position_sp(3), ...
                    uavStates(uavIndex, 3), localLandingField(scenario, 'uav_approach_altitude_m', 0.8)]);
            end
            target.position_sp = localLimitTargetStep(target.position_sp, uavStates(uavIndex, 1:3), scenario, dt);
        end
        target.velocity_sp = [0 0 0];
        target.feedforward_accel_sp = [0 0 0];
        target.control_mode = 'slack_cable_landing';
        target.safety_context = struct( ...
            'min_uav_distance_m', inf, ...
            'min_payload_clearance_m', inf, ...
            'safety_limited', false, ...
            'force_emergency', false);
        target.yaw_sp = localFinalReferenceYaw(scenario);
        target.yaw = target.yaw_sp;
        target.dt_s = dt;
        target.controller_integral = controllerIntegrals(uavIndex, :);
        target.cable_force_feedforward_prev_n = cableFeedforwardStates(uavIndex, :);
        uavState = localUavStateStruct(uavStates(uavIndex, :));
        command = fc_vehicle_controller(uavState, target, scenario, uavIndex, 0.0);
        availableThrust = scenario.vehicle.max_total_thrust_n * localFaultScale(scenario.faults, currentTime, uavIndex);
        command.thrust_n = min(command.thrust_n, availableThrust);
        commands(uavIndex) = orderfields(command, commands(1));
        continue;
    end
    referencePosition = reshape(aux.reference.position, 1, []);
    referenceVelocity = reshape(aux.reference.velocity, 1, []);
    if uavFormationPhysics
        yawRate = localReferenceYawRate(scenario, currentTime - tStart, totalTime, dt);
        centerCorrection = localFormationCenterCorrection(payloadState, aux, scenario);
        target.position_sp = referencePosition + centerCorrection + anchors(uavIndex, :);
        target.velocity_sp = referenceVelocity + localAnchorVelocityFromYawRate(anchors(uavIndex, :), yawRate);
        target.control_mode = 'uav_formation_physics';
        cableCompensationForce = coupling.uavForcesN(uavIndex, :);
    else
        payloadError = referencePosition - payloadState(1:3);
        leadGain = localControllerGain(scenario, 'load_position_lead_gain', [0.45 0.45 0.55]);
        leadLimit = localControllerGain(scenario, 'load_position_lead_limit_m', [1.2 1.2 0.9]);
        velocityFollowGain = localControllerScalarGain(scenario, 'load_velocity_follow_gain', 0.45);

        swingAdaptiveEnabled = isfield(scenario.controller, 'swing_adaptive_gain') ...
            && logical(scenario.controller.swing_adaptive_gain);
        if swingAdaptiveEnabled
            payloadEuler = payloadState(7:9);
            payloadBodyRate = payloadState(10:12);
            swingNorm = norm(payloadEuler(1:2));
            swingScale = 1.0 / (1.0 + 0.6 * max(0, (swingNorm - 0.25) / 0.25));
            swingScale = max(0.65, swingScale);
            leadGain = leadGain .* swingScale;
            velocityFollowGain = velocityFollowGain .* swingScale;
        end
        lead = leadGain .* payloadError + transportLead;
        lead = max(-abs(leadLimit), min(abs(leadLimit), lead));
        preloadBias = [0 0 max(0.0, 0.06 * max(payloadError(3), 0))];
        selfStabilized = isfield(scenario.controller, 'self_stabilize_enabled') ...
            && scenario.controller.self_stabilize_enabled;
        attachmentWorldUav = coupling.attachmentWorldM(uavIndex, :);
        target.position_sp = payloadState(1:3) + anchors(uavIndex, :) + lead + preloadBias;
        target.velocity_sp = payloadState(4:6) + velocityFollowGain .* (referenceVelocity - payloadState(4:6));
        if selfStabilized
            target.position_sp = localProjectCableSetpoint(target.position_sp, attachmentWorldUav, scenario, anchors(uavIndex, :));
        end
        target.control_mode = 'load_transport';
        cableCompensationForce = coupling.tensionsN(uavIndex);
    end
    if ~uavFormationPhysics
        target.position_sp = localLimitTargetStep(target.position_sp, uavStates(uavIndex, 1:3), scenario, dt);
    end
    if ~uavFormationPhysics
        target.position_sp = localApplySafetyTargetOffset(target.position_sp, payloadState, uavStates, scenario, uavIndex);
    end
    if ~uavFormationPhysics
        target.position_sp = localProjectCableSetpoint(target.position_sp, attachmentWorldUav, scenario, anchors(uavIndex, :));
    end
    target.position = target.position_sp;
    target.velocity = target.velocity_sp;
    if isfield(aux.reference, 'acceleration')
        target.feedforward_accel_sp = reshape(aux.reference.acceleration, 1, []);
    else
        target.feedforward_accel_sp = [0 0 0];
    end
    target.safety_context = localSafetyContext(payloadState, uavStates, scenario, uavIndex);
    target.yaw_sp = formationYaw;
    target.yaw = formationYaw;
    target.dt_s = dt;
    target.controller_integral = controllerIntegrals(uavIndex, :);
    target.cable_force_feedforward_prev_n = cableFeedforwardStates(uavIndex, :);
    uavState = localUavStateStruct(uavStates(uavIndex, :));
    command = fc_vehicle_controller(uavState, target, scenario, uavIndex, cableCompensationForce);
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

function derivative = localSelfStabilizedUavDerivative(state, command, scenario)
velocity = reshape(state(4:6), 1, []);
euler = reshape(state(7:9), 1, []);
bodyRate = reshape(state(10:12), 1, []);
if isfield(command, 'desired_accel_mps2')
    accel = reshape(command.desired_accel_mps2, 1, []);
else
    accel = [0 0 0];
end
maxAccel = localVehicleDynamicsField(scenario, 'max_accel_mps2', inf);
if isfinite(maxAccel) && maxAccel > 0
    [accel, ~] = localLimitNorm(accel, maxAccel);
end
drag = scenario.vehicle.drag_coeff_linear;
velocityDot = accel - drag .* velocity;
attitudeDamping = localVehicleDynamicsField(scenario, 'attitude_damping', 0.12);
inertia = reshape(scenario.vehicle.inertia_kgm2, 1, []);
bodyRateDot = (command.torque_nm - attitudeDamping .* bodyRate) ./ max(inertia, eps);
if isfield(command, 'desired_euler_rad')
    desiredEuler = command.desired_euler_rad;
else
    desiredEuler = euler;
end
eulerDot = localWrapAngle(desiredEuler - euler) ./ 0.35;
maxBodyRate = localVehicleDynamicsField(scenario, 'max_body_rate_rads', [inf inf inf]);
eulerDot = max(-reshape(maxBodyRate, 1, []), min(reshape(maxBodyRate, 1, []), eulerDot));
derivative = [velocity, velocityDot, eulerDot, bodyRateDot];
end

function [vectorValue, limited] = localLimitNorm(vectorValue, limit)
limited = false;
if ~isfinite(limit) || limit <= 0
    return;
end
magnitude = norm(vectorValue);
if magnitude > limit && magnitude > 1e-9
    vectorValue = vectorValue ./ magnitude .* limit;
    limited = true;
end
end

function lead = localTransportLeanOffset(payloadState, aux, scenario)
lead = [0 0 0];
if ~isfield(scenario, 'controller') || ~isfield(scenario.controller, 'gains')
    return;
end
controlAccel = reshape(aux.controlAccel, 1, []);
if numel(controlAccel) < 3
    return;
end
transportAccel = controlAccel - [0 0 9.81];
referenceVelocity = reshape(aux.reference.velocity, 1, []);
referencePosition = reshape(aux.reference.position, 1, []);
velocityError = referenceVelocity - payloadState(4:6);
positionError = referencePosition - payloadState(1:3);

accelGain = localControllerGain(scenario, 'cable_direction_lead_gain', [0 0 0]);
velocityGain = localControllerGain(scenario, 'cable_direction_velocity_lead_gain', [0 0 0]);
positionGain = localControllerGain(scenario, 'cable_direction_position_lead_gain', [0 0 0]);
leadLimit = localControllerGain(scenario, 'cable_direction_lead_limit_m', [0 0 0]);

lead = accelGain .* transportAccel + velocityGain .* velocityError + positionGain .* positionError;
lead(3) = 0;
lead = max(-abs(leadLimit), min(abs(leadLimit), lead));
end

function value = localControllerScalarGain(scenario, fieldName, defaultValue)
value = defaultValue;
if isfield(scenario, 'controller') && isfield(scenario.controller, 'gains') && ...
        isfield(scenario.controller.gains, fieldName)
    value = scenario.controller.gains.(fieldName);
end
value = double(value);
end

function yaw = localFormationYaw(scenario, referenceYaw)
yaw = referenceYaw;
if isfield(scenario, 'formation') && isfield(scenario.formation, 'yaw_follow_gain')
    yaw = double(scenario.formation.yaw_follow_gain) .* referenceYaw;
end
if isfield(scenario, 'formation') && isfield(scenario.formation, 'yaw_command_bias_rad')
    yaw = yaw + double(scenario.formation.yaw_command_bias_rad);
end
end

function yaw = localFormationCommandYaw(scenario, payloadState, referenceYaw)
commandYaw = localFormationYaw(scenario, referenceYaw);
if localUavFormationPhysicsEnabled(scenario)
    payloadYaw = payloadState(9);
    yawError = localWrapAngle(referenceYaw - payloadYaw);
    yawRate = payloadState(12);
    correctionGain = localControllerScalarGain(scenario, 'formation_yaw_error_gain', 0.0);
    dampingGain = localControllerScalarGain(scenario, 'formation_yaw_rate_gain', 0.0);
    correctionLimit = abs(localControllerScalarGain(scenario, 'formation_yaw_correction_limit_rad', 0.0));
    correction = correctionGain .* yawError - dampingGain .* yawRate;
    if correctionLimit > 0
        correction = max(-correctionLimit, min(correctionLimit, correction));
    end
    yaw = localWrapAngle(commandYaw + correction);
    return;
end
payloadYaw = payloadState(9);
if isfield(scenario, 'formation') && isfield(scenario.formation, 'yaw_lead_limit_rad')
    leadLimit = abs(double(scenario.formation.yaw_lead_limit_rad));
    if leadLimit > 0
        yawError = localWrapAngle(commandYaw - payloadYaw);
        commandYaw = payloadYaw + max(-leadLimit, min(leadLimit, yawError));
    end
end
yaw = localWrapAngle(commandYaw);
end

function yawRate = localReferenceYawRate(scenario, elapsedTime, totalTime, dt)
step = max([dt, 1e-3]);
beforeTime = max(0.0, elapsedTime - step);
afterTime = min(totalTime, elapsedTime + step);
if afterTime <= beforeTime
    yawRate = 0.0;
    return;
end
beforeRef = fc_generate_reference(scenario.reference, beforeTime, totalTime);
afterRef = fc_generate_reference(scenario.reference, afterTime, totalTime);
yawRate = localWrapAngle(afterRef.yaw - beforeRef.yaw) ./ max(afterTime - beforeTime, eps);
end

function velocity = localAnchorVelocityFromYawRate(anchorOffset, yawRate)
anchorOffset = reshape(anchorOffset, 1, []);
velocity = [-yawRate .* anchorOffset(2), yawRate .* anchorOffset(1), 0.0];
end

function correction = localFormationCenterCorrection(payloadState, aux, scenario)
positionError = reshape(aux.reference.position, 1, []) - payloadState(1:3);
velocityError = reshape(aux.reference.velocity, 1, []) - payloadState(4:6);
positionGain = localControllerGain(scenario, 'formation_center_error_gain', [0 0 0]);
velocityGain = localControllerGain(scenario, 'formation_center_velocity_gain', [0 0 0]);
limit = localControllerGain(scenario, 'formation_center_correction_limit_m', [0 0 0]);
correction = positionGain .* positionError + velocityGain .* velocityError;
correction = max(-abs(limit), min(abs(limit), correction));
end

function targetPosition = localLimitTargetStep(targetPosition, currentPosition, scenario, dt)
maxVelocity = localVehicleDynamicsField(scenario, 'max_velocity_mps', inf);
if ~isfinite(maxVelocity) || maxVelocity <= 0 || dt <= 0
    return;
end
delta = targetPosition - currentPosition;
stepScale = localVehicleDynamicsField(scenario, 'target_step_scale', 1.8);
maxStep = maxVelocity * dt * stepScale;
distance = norm(delta);
if distance > maxStep && distance > 1e-9
    targetPosition = currentPosition + delta ./ distance .* maxStep;
end
end

function targetPosition = localProjectCableSetpoint(targetPosition, attachmentWorld, scenario, fallbackOffset)
cableLength = scenario.cables.length_m;
toSetpoint = targetPosition - attachmentWorld;
setpointDist = norm(toSetpoint);
if localCableConstraintIsTaut(scenario)
    if setpointDist < 1e-9
        toSetpoint = fallbackOffset;
        setpointDist = norm(toSetpoint);
    end
    if setpointDist < 1e-9
        toSetpoint = [0 0 1];
        setpointDist = 1.0;
    end
    targetPosition = attachmentWorld + toSetpoint ./ setpointDist .* cableLength;
    return;
end
if setpointDist > cableLength && setpointDist > 1e-9
    targetPosition = attachmentWorld + (toSetpoint ./ setpointDist) .* cableLength;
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
actualCommands = desiredCommands;
for uavIndex = 1:numel(previousCommands)
    actual = fc_apply_actuator_lag(previousCommands(uavIndex), desiredCommands(uavIndex), dt, timeConstant);
    actual.thrust_n = max(0.0, min(scenario.vehicle.max_total_thrust_n, actual.thrust_n));
    actual.torque_nm = max(-reshape(scenario.vehicle.max_body_torque_nm, 1, []), ...
        min(reshape(scenario.vehicle.max_body_torque_nm, 1, []), actual.torque_nm));
    actual = localCopyCommandDiagnostics(actual, desiredCommands(uavIndex));
    actualCommands(uavIndex) = actual;
end
end

function actual = localCopyCommandDiagnostics(actual, desired)
fields = fieldnames(desired);
for index = 1:numel(fields)
    fieldName = fields{index};
    if ~isfield(actual, fieldName)
        actual.(fieldName) = desired.(fieldName);
    end
end
end

function coupling = localApplyPayloadTensionControl(coupling, aux, scenario)
desiredCableForce = scenario.payload.mass_kg .* reshape(aux.controlAccel, 1, []);

% UDE-like swing disturbance estimation (opt-in via ude_swing_compensation_enabled)
selfStabilized = isfield(scenario.controller, 'self_stabilize_enabled') ...
    && scenario.controller.self_stabilize_enabled;
udeEnabled = isfield(scenario.controller, 'ude_swing_compensation_enabled') ...
    && logical(scenario.controller.ude_swing_compensation_enabled);
if udeEnabled && selfStabilized && isfield(aux, 'payloadEuler') && isfield(aux, 'payloadBodyRate')
    payloadEulerUDE = reshape(aux.payloadEuler, 1, []);
    payloadBodyRateUDE = reshape(aux.payloadBodyRate, 1, []);
    swingLevel = norm(payloadEulerUDE(1:2));
    if swingLevel > 0.15
        lateralCompensation = -scenario.payload.mass_kg * 9.81 * ( ...
            0.02 .* payloadEulerUDE(1:2) + 0.006 .* payloadBodyRateUDE(1:2));
        lateralScale = max(0.60, 1.0 - (swingLevel - 0.15) / 0.40);
        desiredCableForce(1:2) = desiredCableForce(1:2) .* min(1.0, lateralScale) + lateralCompensation;
    end
end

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

desiredMoment = [0 0 0];
if localUseCableWrenchPayloadAttitudeControl(scenario) && ...
        isfield(coupling, 'attachmentVectorsWorldM') && ~isempty(coupling.attachmentVectorsWorldM) && ...
        isfield(aux, 'payloadEuler') && isfield(aux, 'payloadBodyRate')
    attKp = localControllerGain(scenario, 'payload_attitude_kp', [1.0, 1.0, 0.7]);
    attKd = localControllerGain(scenario, 'payload_attitude_kd', [0.6, 0.6, 0.4]);
    payloadEuler = localPayloadAttitudeError(aux.payloadEuler, aux, scenario);
    payloadBodyRate = reshape(aux.payloadBodyRate, 1, []);
    desiredMoment = -(attKp .* payloadEuler + attKd .* payloadBodyRate);
    desiredMoment = localClipPayloadYawMoment(desiredMoment, coupling, scenario);
end

activeTensions = localAllocateVectorTensions( ...
    desiredCableForce, directions, scenario, coupling.attachmentVectorsWorldM, desiredMoment);
coupling.tensionsN = activeTensions;
coupling.payloadForcesN = coupling.tensionsN(:) .* directions;
coupling.uavForcesN = -coupling.payloadForcesN;
coupling.payloadMomentsNm = zeros(size(coupling.payloadForcesN));
for idx = 1:size(coupling.payloadForcesN, 1)
    coupling.payloadMomentsNm(idx, :) = cross(coupling.attachmentVectorsWorldM(idx, :), ...
        coupling.payloadForcesN(idx, :));
end

coupling.tensionForceResidualN = norm(desiredCableForce(1:2) - ...
    sum(activeTensions(:) .* directions(:, 1:2), 1));
end

function tensions = localAllocateVectorTensions(desiredForce, directions, scenario, attachmentVectors, desiredMoment)
minTension = scenario.cables.min_tension_n;
maxTension = scenario.cables.max_tension_n;
uavCount = scenario.vehicle.count;
directions = double(directions);
desiredForce = reshape(desiredForce, 1, []);
if nargin < 4 || isempty(attachmentVectors)
    attachmentVectors = zeros(uavCount, 3);
end
if nargin < 5 || isempty(desiredMoment)
    desiredMoment = [0 0 0];
end
attachmentVectors = double(attachmentVectors);
desiredMoment = reshape(desiredMoment, 1, []);

wrenchMatrix = directions';
desiredWrench = desiredForce';
weights = [1.0; 1.0; 8.0];
if localUseCableWrenchPayloadAttitudeControl(scenario)
    momentMatrix = zeros(3, uavCount);
    for index = 1:uavCount
        momentMatrix(:, index) = cross(attachmentVectors(index, :), directions(index, :))';
    end
    wrenchMatrix = [wrenchMatrix; momentMatrix];
    desiredWrench = [desiredWrench; desiredMoment'];
    weights = [weights; 0.2; 0.2; 1.8];
end

tensions = localBoundedWeightedLeastSquares(wrenchMatrix, desiredWrench, weights, minTension, maxTension);
end

function tensions = localBoundedWeightedLeastSquares(matrixA, vectorB, weights, lowerBound, upperBound)
columnCount = size(matrixA, 2);
weightedA = weights(:) .* matrixA;
weightedB = weights(:) .* vectorB(:);
bestObjective = inf;
bestTensions = [];

for code = 0:(3 ^ columnCount - 1)
    status = localTernaryStatus(code, columnCount);
    freeMask = status == 0;
    candidate = zeros(columnCount, 1);
    candidate(status < 0) = lowerBound;
    candidate(status > 0) = upperBound;

    if any(freeMask)
        rhs = weightedB - weightedA(:, ~freeMask) * candidate(~freeMask);
        freeSolution = weightedA(:, freeMask) \ rhs;
        if any(freeSolution < lowerBound - 1e-7 | freeSolution > upperBound + 1e-7)
            continue;
        end
        candidate(freeMask) = max(lowerBound, min(upperBound, freeSolution));
    end

    produced = matrixA * candidate;
    residual = weights(:) .* (produced - vectorB(:));
    verticalShortfall = max(0.0, vectorB(3) - produced(3));
    balancePenalty = 1e-4 * sum((candidate - mean(candidate)) .^ 2);
    objective = residual' * residual + (25.0 * verticalShortfall) ^ 2 + balancePenalty;
    if objective < bestObjective
        bestObjective = objective;
        bestTensions = candidate;
    end
end

if isempty(bestTensions)
    unconstrained = weightedA \ weightedB;
    bestTensions = max(lowerBound, min(upperBound, unconstrained));
end
tensions = reshape(bestTensions, 1, []);
end

function status = localTernaryStatus(code, width)
status = zeros(1, width);
for index = 1:width
    digit = mod(code, 3);
    status(index) = digit - 1;
    code = floor(code / 3);
end
end

function swingAccel = localSwingAcceleration(payloadState, payloadAccel, aux, scenario)
swingAngle = payloadState(7);
swingRate = payloadState(8);
antiSwingMode = localAntiSwingMode(scenario);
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

function phase = localMissionPhase(scenario, elapsedTime)
phase = "transport";
if ~isfield(scenario, 'reference') || ~isfield(scenario.reference, 'segment_labels') || ...
        ~isfield(scenario.reference, 'segment_hold_end_s')
    return;
end
labels = string(scenario.reference.segment_labels);
if isempty(labels)
    return;
end
if isfield(scenario.reference, 'total_duration_s') && elapsedTime >= scenario.reference.total_duration_s - 1e-12
    phase = "complete";
    return;
end
segmentHoldEnd = reshape(double(scenario.reference.segment_hold_end_s), [], 1);
segmentIndex = find(elapsedTime <= segmentHoldEnd + 1e-12, 1, 'first');
if isempty(segmentIndex)
    segmentIndex = numel(labels);
end
segmentIndex = max(1, min(numel(labels), segmentIndex));
phase = labels(segmentIndex);
end

function enabled = localSlackLandingEnabled(scenario)
enabled = false;
if ~isfield(scenario, 'mission') || ~isfield(scenario.mission, 'landing') || ...
        ~isfield(scenario.mission.landing, 'mode')
    return;
end
enabled = strcmp(char(string(scenario.mission.landing.mode)), 'slack_cable_land_connected');
end

function enabled = localUavFormationPhysicsEnabled(scenario)
enabled = isfield(scenario, 'controller') && isfield(scenario.controller, 'transport_control') && ...
    strcmp(char(string(scenario.controller.transport_control)), 'uav_formation_physics');
end

function mode = localAntiSwingMode(scenario)
mode = 'none';
if isfield(scenario, 'controller') && isfield(scenario.controller, 'anti_swing_mode') && ...
        ~isempty(scenario.controller.anti_swing_mode)
    mode = char(string(scenario.controller.anti_swing_mode));
end
end

function released = localSlackLandingCableReleased(scenario, missionPhase, payloadState)
released = localSlackLandingEnabled(scenario) && ...
    (strcmp(string(missionPhase), "uav_land") || strcmp(string(missionPhase), "complete"));
end

function coupling = localReleaseCableTensions(coupling)
coupling.tensionsN(:) = 0.0;
coupling.payloadForcesN(:) = 0.0;
coupling.uavForcesN(:) = 0.0;
coupling.payloadMomentsNm(:) = 0.0;
coupling.tensionForceResidualN = 0.0;
end

function positions = localUavLandingPositions(scenario)
uavCount = scenario.vehicle.count;
finalPayload = localFinalPayloadPosition(scenario);
offsets = scenario.formation.anchors_body_m;
offsets(:, 3) = localUavLandedAltitude(scenario);
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'uav_touchdown_offsets_body_m')
    offsets = double(scenario.mission.landing.uav_touchdown_offsets_body_m);
end
if size(offsets, 1) ~= uavCount
    offsets = offsets(1:min(end, uavCount), :);
    if size(offsets, 1) < uavCount
        offsets = [offsets; zeros(uavCount - size(offsets, 1), 3)]; %#ok<AGROW>
    end
end
offsets = localRotateOffsetsYaw(offsets, localFinalReferenceYaw(scenario));
positions = finalPayload + offsets;
positions(:, 3) = offsets(:, 3);
end

function value = localLandingField(scenario, fieldName, defaultValue)
value = defaultValue;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, fieldName)
    value = double(scenario.mission.landing.(fieldName));
end
end

function position = localFinalPayloadPosition(scenario)
waypoints = scenario.reference.waypoints;
if iscell(waypoints)
    waypoints = cell2mat(waypoints);
end
position = reshape(double(waypoints(end, :)), 1, []);
position(3) = localPayloadGroundHeight(scenario);
end

function height = localPayloadGroundHeight(scenario)
height = 0.0;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'payload_ground_height_m')
    height = double(scenario.mission.landing.payload_ground_height_m);
end
end

function altitude = localUavLandedAltitude(scenario)
altitude = 0.03;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'uav_landed_altitude_m')
    altitude = double(scenario.mission.landing.uav_landed_altitude_m);
end
end

function placed = localPayloadPlaced(payloadState, scenario)
finalPayload = localFinalPayloadPosition(scenario);
tolerance = 0.15;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'payload_place_tolerance_m')
    tolerance = double(scenario.mission.landing.payload_place_tolerance_m);
end
placed = norm(payloadState(1:3) - finalPayload) <= tolerance && ...
    abs(payloadState(3) - localPayloadGroundHeight(scenario)) <= 0.03 && ...
    norm(payloadState(4:6)) <= 0.08 && ...
    norm(localWrapAngle(payloadState(7:8))) <= 2 * pi / 180;
end

function landed = localUavLanded(uavStates, scenario)
if localLandInPlaceAfterRelease(scenario)
    altitude = localUavLandedAltitude(scenario);
    landed = all(abs(uavStates(:, 3) - altitude) <= 0.08) && ...
        all(vecnorm(uavStates(:, 4:6), 2, 2) <= 0.10);
    return;
end
targets = localUavLandingPositions(scenario);
tolerance = 0.08;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'uav_land_tolerance_m')
    tolerance = double(scenario.mission.landing.uav_land_tolerance_m);
end
landed = true;
for index = 1:size(uavStates, 1)
    landed = landed && norm(uavStates(index, 1:3) - targets(index, :)) <= tolerance && ...
        norm(uavStates(index, 4:6)) <= 0.10;
end
end

function enabled = localLandInPlaceAfterRelease(scenario)
enabled = false;
if isfield(scenario, 'mission') && isfield(scenario.mission, 'landing') && ...
        isfield(scenario.mission.landing, 'uav_land_horizontal_mode')
    enabled = strcmp(char(string(scenario.mission.landing.uav_land_horizontal_mode)), 'in_place_after_release');
end
end

function moment = localClipPayloadYawMoment(moment, coupling, scenario)
if numel(moment) < 3
    return;
end
configuredLimit = inf;
if isfield(scenario, 'controller') && isfield(scenario.controller, 'gains') && ...
        isfield(scenario.controller.gains, 'payload_yaw_moment_limit_nm')
    configuredLimit = double(scenario.controller.gains.payload_yaw_moment_limit_nm);
end
geometryLimit = inf;
if isfield(coupling, 'attachmentVectorsWorldM') && isfield(coupling, 'directions')
    yawLevers = zeros(size(coupling.directions, 1), 1);
    for index = 1:size(coupling.directions, 1)
        lever = cross(coupling.attachmentVectorsWorldM(index, :), coupling.directions(index, :));
        yawLevers(index) = abs(lever(3));
    end
    geometryLimit = 0.45 * scenario.cables.max_tension_n * sum(yawLevers);
end
limit = min(configuredLimit, geometryLimit);
if isfinite(limit) && limit > 0
    moment(3) = max(-limit, min(limit, moment(3)));
end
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

function [payloadState, uavStates, clampDiagnostics] = localClampState(payloadState, uavStates, scenario, missionPhase)
if nargin < 4 || isempty(missionPhase)
    missionPhase = "transport";
end
clampDiagnostics = localPayloadClampDiagnostics(payloadState(7:9), scenario);
if payloadState(3) < 0
    payloadState(3) = 0;
    if payloadState(6) < 0
        payloadState(6) = 0;
    end
end
payloadState = localApplyPayloadGroundContact(payloadState, scenario, missionPhase);
[payloadState(7:9), clampDiagnostics] = localClampPayloadEuler(payloadState(7:9), scenario);
payloadState(10:12) = localClampPayloadBodyRate(payloadState(10:12), scenario);
uavStates = localConstrainCableLengths(payloadState, uavStates, scenario, missionPhase);
uavStates = localEnforceSafetySeparation(payloadState, uavStates, scenario, missionPhase);
uavStates = localConstrainCableLengths(payloadState, uavStates, scenario, missionPhase);
for uavIndex = 1:size(uavStates, 1)
    if uavStates(uavIndex, 3) < 0
        uavStates(uavIndex, 3) = 0;
    end
    if uavStates(uavIndex, 3) <= 0.035 && uavStates(uavIndex, 6) < 0
        uavStates(uavIndex, 6) = 0;
        uavStates(uavIndex, 4:5) = 0.4 .* uavStates(uavIndex, 4:5);
    end
    uavStates(uavIndex, 7:9) = localClampEuler(uavStates(uavIndex, 7:9), scenario);
    uavStates(uavIndex, 10:12) = localClampBodyRate(uavStates(uavIndex, 10:12), scenario);
end
end

function payloadState = localApplyPayloadGroundContact(payloadState, scenario, missionPhase)
groundHeight = localPayloadGroundHeight(scenario);
if payloadState(3) > groundHeight + 1e-6
    return;
end
payloadState(3) = groundHeight;
if payloadState(6) < 0
    payloadState(6) = 0;
end
linearScale = 0.35;
angularScale = 0.35;
if strcmp(string(missionPhase), "uav_land") || strcmp(string(missionPhase), "complete")
    linearScale = 0.18;
    angularScale = 0.10;
end
if isfield(scenario.payload, 'ground_contact_damping')
    if isfield(scenario.payload.ground_contact_damping, 'linear_xy')
        linearScale = double(scenario.payload.ground_contact_damping.linear_xy);
    end
    if isfield(scenario.payload.ground_contact_damping, 'angular')
        angularScale = double(scenario.payload.ground_contact_damping.angular);
    end
end
payloadState(4:5) = linearScale .* payloadState(4:5);
payloadState(10:12) = angularScale .* payloadState(10:12);
payloadState(7:8) = angularScale .* payloadState(7:8);
end

function uavStates = localConstrainCableLengths(payloadState, uavStates, scenario, missionPhase)
if localUavFormationPhysicsEnabled(scenario)
    return;
end
if nargin >= 4 && localSlackLandingCableReleased(scenario, missionPhase, payloadState)
    return;
end
attachmentWorld = localPayloadAttachmentWorld(scenario, payloadState);
cableLength = scenario.cables.length_m;
payloadVelocity = payloadState(4:6);
tautConstraint = localCableConstraintIsTaut(scenario);
nominalOffsets = localFeasibleFormationOffsets(scenario, payloadState(9));
for uavIndex = 1:size(uavStates, 1)
    attachment = attachmentWorld(uavIndex, :);
    cableVector = uavStates(uavIndex, 1:3) - attachment;
    distance = norm(cableVector);
    if ~tautConstraint && (distance <= cableLength || distance < 1e-9)
        continue;
    end
    if distance < 1e-9
        attachmentOffset = attachment - payloadState(1:3);
        direction = nominalOffsets(uavIndex, :) - attachmentOffset;
        directionNorm = norm(direction);
        if directionNorm < 1e-9
            direction = [0 0 1];
            directionNorm = 1.0;
        end
        direction = direction ./ directionNorm;
    else
        direction = cableVector ./ distance;
    end
    uavStates(uavIndex, 1:3) = attachment + direction .* cableLength;
    attachmentVelocity = payloadVelocity + cross(payloadState(10:12), attachment - payloadState(1:3));
    relativeVelocity = uavStates(uavIndex, 4:6) - attachmentVelocity;
    radialSpeed = dot(relativeVelocity, direction);
    if tautConstraint || radialSpeed > 0
        uavStates(uavIndex, 4:6) = uavStates(uavIndex, 4:6) - radialSpeed .* direction;
    end
end
end

function uavStates = localEnforceSafetySeparation(payloadState, uavStates, scenario, missionPhase)
if nargin < 4
    missionPhase = "transport";
end
minUavSeparation = localVehicleDynamicsField(scenario, 'min_uav_separation_m', localDefaultMinUavSeparation(scenario));
minPayloadClearance = localVehicleDynamicsField(scenario, 'min_payload_clearance_m', 0.65);
payloadPosition = payloadState(1:3);
anchors = localFeasibleFormationOffsets(scenario, localFormationYaw(scenario, payloadState(9)));
enforcePayloadClearance = ~localSlackLandingCableReleased(scenario, missionPhase, payloadState) && ...
    ~localUavFormationPhysicsEnabled(scenario);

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

    if enforcePayloadClearance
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
end

function anchors = localFormationAnchors(scenario)
anchors = scenario.formation.anchors_body_m;
if iscell(anchors)
    anchors = cell2mat(anchors);
end
end

function offsets = localFeasibleFormationOffsets(scenario, yaw)
if nargin < 2 || isempty(yaw)
    yaw = 0.0;
end
anchors = localFormationAnchors(scenario);
attachPoints = localPayloadAttachPoints(scenario);
cableLength = scenario.cables.length_m;
offsets = anchors;
for index = 1:size(anchors, 1)
    fromAttachment = anchors(index, :) - attachPoints(index, :);
    distance = norm(fromAttachment);
    if localCableConstraintIsTaut(scenario)
        if distance < 1e-9
            fromAttachment = [0 0 1];
            distance = 1.0;
        end
        offsets(index, :) = attachPoints(index, :) + fromAttachment ./ distance .* cableLength;
    elseif distance > cableLength && distance > 1e-9
        offsets(index, :) = attachPoints(index, :) + fromAttachment ./ distance .* cableLength;
    end
end
offsets = localRotateOffsetsYaw(offsets, yaw);
end

function taut = localCableConstraintIsTaut(scenario)
taut = false;
if ~isfield(scenario, 'cables')
    return;
end
if isfield(scenario.cables, 'constraint_mode')
    taut = strcmp(char(string(scenario.cables.constraint_mode)), 'taut');
end
if isfield(scenario.cables, 'enforce_taut')
    taut = taut || logical(scenario.cables.enforce_taut);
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
euler = localWrapAngle(reshape(euler, 1, []));
end

function errorEuler = localPayloadAttitudeError(payloadEuler, aux, scenario)
payloadEuler = localWrapPayloadEuler(payloadEuler);
desiredYaw = 0.0;
if isfield(aux, 'reference') && isfield(aux.reference, 'yaw') && ~isempty(aux.reference.yaw)
    desiredYaw = aux.reference.yaw;
elseif isfield(scenario, 'reference') && isfield(scenario.reference, 'yaw_rad')
    desiredYaw = scenario.reference.yaw_rad;
end
desiredEuler = [0 0 desiredYaw];
errorEuler = localWrapAngle(payloadEuler - desiredEuler);
end

function enabled = localUseCableWrenchPayloadAttitudeControl(scenario)
enabled = false;
if ~isfield(scenario, 'controller') || ~isfield(scenario.controller, 'payload_attitude_control')
    return;
end
mode = char(string(scenario.controller.payload_attitude_control));
enabled = strcmp(mode, 'cable_wrench');
end

function [euler, diagnostics] = localClampPayloadEuler(euler, scenario)
euler = localWrapPayloadEuler(euler);
diagnostics = localPayloadClampDiagnostics(euler, scenario);
safetyLimit = localPayloadSafetyAttitudeLimit(scenario);
limitCount = min(numel(safetyLimit), numel(euler));
clampedEuler = euler;
for idx = 1:limitCount
    if isfinite(safetyLimit(idx)) && safetyLimit(idx) > 0
        clampedEuler(idx) = max(-safetyLimit(idx), min(safetyLimit(idx), clampedEuler(idx)));
    end
end
diagnostics.payloadAttitudeSafetyClamped = any(abs(clampedEuler - euler) > 1e-12);
diagnostics.payloadAttitudeLimitActive = diagnostics.payloadAttitudeLimitActive || ...
    diagnostics.payloadAttitudeSafetyClamped;
euler = clampedEuler;
end

function diagnostics = localPayloadClampDiagnostics(euler, scenario)
euler = localWrapPayloadEuler(euler);
[~, active] = localPayloadSoftLimitBodyRateAccel(euler, [0 0 0], scenario);
diagnostics = struct();
diagnostics.payloadEulerPreLimitRad = euler;
diagnostics.payloadAttitudeLimitActive = active;
diagnostics.payloadAttitudeSafetyClamped = false;
end

function [bodyRateAccel, active] = localPayloadSoftLimitBodyRateAccel(euler, bodyRate, scenario)
bodyRateAccel = [0 0 0];
active = false;
limit = localPayloadAttitudeLimit(scenario);
if isempty(limit)
    return;
end
euler = localWrapPayloadEuler(euler);
bodyRate = reshape(bodyRate, 1, []);
bodyRate = [bodyRate, zeros(1, max(0, 3 - numel(bodyRate)))];
softStartScale = localControllerScalarGain(scenario, 'payload_attitude_soft_limit_start_ratio', 0.80);
softStartScale = max(0.05, min(0.98, softStartScale));
softKp = localControllerScalarGain(scenario, 'payload_attitude_soft_limit_kp', 1500.0);
softKd = localControllerScalarGain(scenario, 'payload_attitude_soft_limit_kd', 100.0);
overshootKp = localControllerScalarGain(scenario, 'payload_attitude_soft_limit_overshoot_kp', 4500.0);
limitCount = min([2, numel(limit), numel(euler)]);
for idx = 1:limitCount
    if ~isfinite(limit(idx)) || limit(idx) <= 0
        continue;
    end
    softStart = softStartScale .* limit(idx);
    angle = euler(idx);
    angleMagnitude = abs(angle);
    if angleMagnitude <= softStart
        continue;
    end
    direction = sign(angle);
    if direction == 0
        direction = 1;
    end
    excess = angleMagnitude - softStart;
    overshoot = max(0.0, angleMagnitude - limit(idx));
    bodyRateAccel(idx) = bodyRateAccel(idx) ...
        - direction .* (softKp .* excess + overshootKp .* overshoot) ...
        - softKd .* bodyRate(idx);
    active = true;
end
end

function limit = localPayloadAttitudeLimit(scenario)
limit = [];
if ~isfield(scenario, 'payload') || ~isfield(scenario.payload, 'max_attitude_rad')
    return;
end
limit = reshape(abs(double(scenario.payload.max_attitude_rad)), 1, []);
if isscalar(limit)
    limit = [limit limit inf];
elseif numel(limit) == 2
    limit = [limit inf];
end
limit = [limit, inf(1, max(0, 3 - numel(limit)))];
limit = limit(1:3);
end

function safetyLimit = localPayloadSafetyAttitudeLimit(scenario)
limit = localPayloadAttitudeLimit(scenario);
if isempty(limit)
    safetyLimit = [inf inf inf];
    return;
end
safetyScale = localControllerScalarGain(scenario, 'payload_attitude_safety_limit_scale', 1.45);
safetyScale = max(1.0, safetyScale);
safetyLimit = limit .* safetyScale;
safetyLimit(~isfinite(limit)) = inf;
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
    requiredEndTime = tStart + referenceCompleteTime + terminalConfig.hold_s;
    if simulationEndTime + 1e-12 < requiredEndTime
        error('fc_simulate_scenario:invalidTiming', ...
            ['solver.max_t_end_s %.6g s is earlier than the planned reference completion ' ...
             'plus terminal hold time %.6g s. Increase max_t_end_s or use stop_condition="fixed_time" for smoke tests.'], ...
            simulationEndTime, requiredEndTime);
    end
else
    simulationEndTime = tEnd;
end
end

function [holdElapsed, settled] = localTerminalStatus(payloadState, uavStates, currentTime, tStart, scenario, terminalConfig, holdElapsed, dt)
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
payloadAttitude = norm(localWrapAngle(payloadState(7:9) - [0 0 localFinalReferenceYaw(scenario)]));

isInside = positionError <= terminalConfig.position_tolerance_m && ...
    payloadSpeed <= terminalConfig.speed_tolerance_mps && ...
    payloadAttitude <= terminalConfig.attitude_tolerance_rad;
if localSlackLandingEnabled(scenario)
    isInside = isInside && ...
        localPayloadPlaced(payloadState, scenario) && ...
        localUavLanded(uavStates, scenario);
end
if isInside
    holdElapsed = holdElapsed + dt;
else
    holdElapsed = 0.0;
end
settled = holdElapsed >= terminalConfig.hold_s;
end

function yaw = localFinalReferenceYaw(scenario)
yaw = 0.0;
if ~isfield(scenario, 'reference')
    return;
end
referenceCfg = scenario.reference;
if isfield(referenceCfg, 'yaw_waypoints_rad') && ~isempty(referenceCfg.yaw_waypoints_rad)
    yawWaypoints = reshape(double(referenceCfg.yaw_waypoints_rad), [], 1);
    yaw = yawWaypoints(end);
    return;
end
if isfield(referenceCfg, 'heading_mode') && strcmp(char(string(referenceCfg.heading_mode)), 'spin')
    yawRate = 0.25;
    if isfield(referenceCfg, 'yaw_rate_rads')
        yawRate = referenceCfg.yaw_rate_rads;
    end
    totalDuration = 0.0;
    if isfield(referenceCfg, 'total_duration_s')
        totalDuration = referenceCfg.total_duration_s;
    end
    yaw = yawRate * totalDuration;
    return;
end
if isfield(referenceCfg, 'heading_mode') && strcmp(char(string(referenceCfg.heading_mode)), 'path_tangent') ...
        && isfield(referenceCfg, 'waypoints')
    waypoints = referenceCfg.waypoints;
    if iscell(waypoints)
        waypoints = cell2mat(waypoints);
    end
    if size(waypoints, 1) >= 2
        delta = waypoints(end, :) - waypoints(end - 1, :);
        if norm(delta(1:2)) > 1e-9
            yaw = atan2(delta(2), delta(1));
        end
    end
end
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

function offsets = localRotateOffsetsYaw(offsets, yaw)
cy = cos(yaw);
sy = sin(yaw);
rotation = [
    cy, -sy, 0
    sy, cy, 0
    0, 0, 1
];
offsets = (rotation * offsets')';
end

function distance = localMaxPairwiseDistance(points)
distance = 0.0;
for first = 1:size(points, 1)
    for second = first + 1:size(points, 1)
        distance = max(distance, norm(points(first, :) - points(second, :)));
    end
end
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
euler(3) = localWrapAngle(euler(3));
end

function bodyRate = localClampBodyRate(bodyRate, scenario)
maxRate = [3 3 2];
if isfield(scenario.vehicle, 'dynamics') && isfield(scenario.vehicle.dynamics, 'max_body_rate_rads')
    maxRate = reshape(scenario.vehicle.dynamics.max_body_rate_rads, 1, []);
end
bodyRate = max(-maxRate, min(maxRate, bodyRate));
end

function wrapped = localWrapAngle(angleValue)
wrapped = mod(angleValue + pi, 2 * pi) - pi;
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
