function derivative = fc_vehicle_dynamics(state, command, scenario, cableForceN)
%FC_VEHICLE_DYNAMICS Simplified 6-DoF quadrotor rigid-body dynamics.

if nargin < 4
    cableForceN = [0 0 0];
end

velocity = reshape(state(4:6), 1, []);
euler = reshape(state(7:9), 1, []);
bodyRate = reshape(state(10:12), 1, []);

mass = scenario.vehicle.mass_kg;
inertia = reshape(scenario.vehicle.inertia_kgm2, 1, []);
gravity = [0 0 -9.81];
drag = scenario.vehicle.drag_coeff_linear;

rotation = localRotationMatrix(euler);
thrustWorld = (rotation * [0; 0; command.thrust_n])';
if isscalar(cableForceN)
    cableForce = [0 0 -cableForceN];
else
    cableForce = reshape(cableForceN, 1, []);
end
accel = thrustWorld ./ mass + cableForce ./ mass + gravity - drag .* velocity;

attitudeDamping = localVehicleLimit(scenario, 'attitude_damping', 0.12);
bodyRateDot = (command.torque_nm - attitudeDamping .* bodyRate) ./ max(inertia, eps);
eulerDot = bodyRate;

derivative = [velocity, accel, eulerDot, bodyRateDot];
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

function value = localVehicleLimit(scenario, fieldName, defaultValue)
value = defaultValue;
if isfield(scenario.vehicle, 'dynamics') && isfield(scenario.vehicle.dynamics, fieldName)
    value = scenario.vehicle.dynamics.(fieldName);
end
end
