function coupling = fc_compute_cable_forces(payloadState, uavStates, scenario)
%FC_COMPUTE_CABLE_FORCES Compute cable force pairs between payload and UAVs.

payloadPosition = reshape(payloadState.position, 1, []);
payloadVelocity = reshape(payloadState.velocity, 1, []);
payloadEuler = localPayloadField(payloadState, 'euler', [0 0 0]);
payloadBodyRate = localPayloadField(payloadState, 'bodyRate', [0 0 0]);
uavCount = scenario.vehicle.count;

attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end
if size(attachPoints, 1) ~= uavCount
    attachPoints = scenario.formation.anchors_body_m;
    if iscell(attachPoints)
        attachPoints = cell2mat(attachPoints);
    end
end

cable = localCableElementConfig(scenario);

payloadForces = zeros(uavCount, 3);
uavForces = zeros(uavCount, 3);
directions = zeros(uavCount, 3);
lengths = zeros(uavCount, 1);
tensions = zeros(uavCount, 1);
attachmentWorld = zeros(uavCount, 3);
attachmentVectorsWorld = zeros(uavCount, 3);
payloadMoments = zeros(uavCount, 3);
rotation = localRotationMatrix(payloadEuler);
centerOfMassBody = localCenterOfMassBody(scenario);

for index = 1:uavCount
    attachmentVectorWorld = (rotation * (attachPoints(index, :) - centerOfMassBody)')';
    attachmentVectorsWorld(index, :) = attachmentVectorWorld;
    attachmentWorld(index, :) = payloadPosition + attachmentVectorWorld;
    attachmentVelocity = payloadVelocity + cross(payloadBodyRate, attachmentVectorWorld);
    uavPosition = uavStates(index, 1:3);
    uavVelocity = uavStates(index, 4:6);
    [forceOnPayload, forceOnUav, cableState] = fc_compute_cable_element_force( ...
        attachmentWorld(index, :), attachmentVelocity, uavPosition, uavVelocity, cable);
    cableVector = uavPosition - attachmentWorld(index, :);
    if cableState.current_length < 1e-9
        direction = [0 0 1];
    else
        direction = cableVector ./ cableState.current_length;
    end
    if direction(3) <= 0
        cableState.tension = 0.0;
        cableState.is_taut = false;
        forceOnPayload = [0 0 0];
        forceOnUav = [0 0 0];
    end

    directions(index, :) = direction;
    lengths(index) = cableState.current_length;
    tensions(index) = cableState.tension;
    payloadForces(index, :) = forceOnPayload;
    uavForces(index, :) = forceOnUav;
    payloadMoments(index, :) = cross(attachmentVectorWorld, payloadForces(index, :));
end

coupling = struct();
coupling.payloadForcesN = payloadForces;
coupling.uavForcesN = uavForces;
coupling.tensionsN = reshape(tensions, 1, []);
coupling.directions = directions;
coupling.lengthsM = reshape(lengths, 1, []);
coupling.attachmentWorldM = attachmentWorld;
coupling.attachmentVectorsWorldM = attachmentVectorsWorld;
coupling.payloadMomentsNm = payloadMoments;
coupling.tensionForceResidualN = 0.0;
end

function cable = localCableElementConfig(scenario)
cable = scenario.cables;
cable.l0 = scenario.cables.length_m;
if isfield(scenario.cables, 'stiffness_npm')
    cable.k = scenario.cables.stiffness_npm;
elseif ~isfield(scenario.cables, 'k') && ...
        ~(isfield(scenario.cables, 'youngs_modulus_pa') && isfield(scenario.cables, 'area_m2')) && ...
        ~(isfield(scenario.cables, 'E') && isfield(scenario.cables, 'A'))
    defaultExtension = max(0.02 * scenario.cables.length_m, 0.02);
    cable.k = max(scenario.cables.max_tension_n - scenario.cables.min_tension_n, eps) ./ defaultExtension;
end
if isfield(scenario.cables, 'damping_nsm')
    cable.c = scenario.cables.damping_nsm;
end
if isfield(scenario.cables, 'max_tension_n')
    cable.max_tension = scenario.cables.max_tension_n;
end
end

function value = localPayloadField(payloadState, fieldName, defaultValue)
value = defaultValue;
if isfield(payloadState, fieldName) && ~isempty(payloadState.(fieldName))
    value = reshape(payloadState.(fieldName), 1, []);
end
end

function centerOfMassBody = localCenterOfMassBody(scenario)
centerOfMassBody = [0 0 0];
if isfield(scenario.payload, 'center_of_mass_body_m')
    centerOfMassBody = reshape(scenario.payload.center_of_mass_body_m, 1, []);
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
