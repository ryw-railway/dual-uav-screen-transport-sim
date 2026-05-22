function handles = fc_update_vehicle_model(ax, handles, position, euler, scale, thrustRatio)
%FC_UPDATE_VEHICLE_MODEL Create or update a quadrotor model without delete/recreate.

if nargin < 5 || isempty(scale)
    scale = 0.6;
end
if nargin < 6 || isempty(thrustRatio)
    thrustRatio = 0.0;
end

if isempty(handles) || ~all(isgraphics(handles))
    try delete(handles(isgraphics(handles))); catch; end
    handles = fc_render_vehicle_model(ax, position, euler, scale, thrustRatio);
    return;
end

if isempty(ax) || ~isvalid(ax)
    return;
end

position = reshape(position, 1, []);
rotation = localRotationMatrix(reshape(euler, 1, []));

armX = scale .* [-1 0 0; 1 0 0];
armY = scale .* [0 -1 0; 0 1 0];
rotors = scale .* [1 0 0; -1 0 0; 0 1 0; 0 -1 0];
body = scale .* [0.22 0.12 0; -0.16 0.12 0; -0.20 0 0; -0.16 -0.12 0; 0.22 -0.12 0; 0.30 0 0; 0.22 0.12 0];
nose = scale .* [0 0 0; 0.42 0 0];

armXw = localTransform(armX, rotation, position);
armYw = localTransform(armY, rotation, position);
rotorW = localTransform(rotors, rotation, position);
bodyW = localTransform(body, rotation, position);
noseW = localTransform(nose, rotation, position);

color = localThrustColor(thrustRatio);

nHandles = numel(handles);
if nHandles >= 1, set(handles(1), 'XData', armXw(:,1), 'YData', armXw(:,2), 'ZData', armXw(:,3)); end
if nHandles >= 2, set(handles(2), 'XData', armYw(:,1), 'YData', armYw(:,2), 'ZData', armYw(:,3)); end
if nHandles >= 3, set(handles(3), 'Vertices', bodyW); end
if nHandles >= 4, set(handles(4), 'XData', noseW(:,1), 'YData', noseW(:,2), 'ZData', noseW(:,3)); end
if nHandles >= 5, set(handles(5), 'XData', position(1), 'YData', position(2), 'ZData', position(3)); end

theta = linspace(0, 2*pi, 24);
circleLocal = scale * 0.18 .* [cos(theta(:)), sin(theta(:)), zeros(numel(theta), 1)];
for r = 1:4
    circleWorld = localTransform(circleLocal + rotors(r,:), rotation, position);
    hi = 5 + (r-1)*3 + 1;
    if nHandles >= hi
        set(handles(hi), 'Vertices', circleWorld, 'FaceColor', color, ...
            'FaceAlpha', 0.14 + 0.18 * min(1, thrustRatio));
    end
    hi = 5 + (r-1)*3 + 2;
    if nHandles >= hi
        set(handles(hi), 'XData', circleWorld(:,1), 'YData', circleWorld(:,2), 'ZData', circleWorld(:,3), 'Color', color);
    end
    hi = 5 + (r-1)*3 + 3;
    if nHandles >= hi
        set(handles(hi), 'XData', rotorW(r,1), 'YData', rotorW(r,2), 'ZData', rotorW(r,3));
    end
end

axisLocal = scale * 0.45 .* [0 0 0; 1 0 0; 0 0 0; 0 1 0; 0 0 0; 0 0 1];
axisWorld = localTransform(axisLocal, rotation, position);
for a = 1:3
    ai = 17 + a;
    rs = (a-1)*2 + 1;
    if nHandles >= ai
        set(handles(ai), 'XData', axisWorld(rs:rs+1,1), 'YData', axisWorld(rs:rs+1,2), 'ZData', axisWorld(rs:rs+1,3));
    end
end
end

function points = localTransform(localPoints, rotation, position)
points = (rotation * localPoints')' + position;
end

function color = localThrustColor(thrustRatio)
ratio = max(0, min(1.2, thrustRatio)) / 1.2;
color = max(0, min(1, [0.1 + 0.8 * ratio, 0.55 * (1 - ratio) + 0.2, 0.95 * (1 - ratio) + 0.1]));
end

function rotation = localRotationMatrix(euler)
roll = euler(1); pitch = euler(2); yaw = euler(3);
cr = cos(roll); sr = sin(roll);
cp = cos(pitch); sp = sin(pitch);
cy = cos(yaw); sy = sin(yaw);
rotation = [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr; sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr; -sp, cp*sr, cp*cr];
end
