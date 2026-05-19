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

restLength = scenario.cables.length_m;
minTension = scenario.cables.min_tension_n;
maxTension = scenario.cables.max_tension_n;
stiffness = localCableStiffness(scenario);
damping = scenario.cables.damping_gain * stiffness;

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
    cableVector = uavPosition - attachmentWorld(index, :);
    cableLength = norm(cableVector);
    if cableLength < 1e-9
        direction = [0 0 1];
    else
        direction = cableVector ./ cableLength;
    end
    stretch = max(0.0, cableLength - restLength);
    relativeSpeed = dot(uavVelocity - attachmentVelocity, direction);
    isTaut = cableLength >= restLength - 1e-6;
    if isTaut
        tension = minTension + stiffness * stretch + damping * max(0.0, relativeSpeed);
        tension = max(minTension, min(maxTension, tension));
    else
        tension = 0.0;
    end

    directions(index, :) = direction;
    lengths(index) = cableLength;
    tensions(index) = tension;
    payloadForces(index, :) = tension .* direction;
    uavForces(index, :) = -payloadForces(index, :);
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
end

function stiffness = localCableStiffness(scenario)
defaultExtension = max(scenario.cables.length_m, 1.0);
stiffness = (scenario.cables.max_tension_n - scenario.cables.min_tension_n) / defaultExtension;
if isfield(scenario.cables, 'stiffness_npm')
    stiffness = scenario.cables.stiffness_npm;
end
stiffness = max(stiffness, eps);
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
