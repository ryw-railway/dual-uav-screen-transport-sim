function [forceOnA, forceOnB, state] = fc_compute_cable_element_force(pA, vA, pB, vB, cable)
%FC_COMPUTE_CABLE_ELEMENT_FORCE Tension-only spring-damper cable element.

pA = localRow3(pA);
vA = localRow3(vA);
pB = localRow3(pB);
vB = localRow3(vB);

l0 = localCableLength(cable);
k = localCableStiffness(cable, l0);
c = localCableDamping(cable, k);
maxTension = localOptionalPositive(cable, {'max_tension', 'max_tension_n'}, inf);

r = pB - pA;
currentLength = norm(r);
if currentLength <= eps
    direction = [0 0 0];
else
    direction = r ./ currentLength;
end

rawElongation = currentLength - l0;
elongation = max(0.0, rawElongation);
relativeSpeed = dot(vB - vA, direction);
tension = 0.0;
isBroken = false;
engagementRatio = 0.0;
if rawElongation > 0 && currentLength > eps
    engagementRatio = localCableEngagementRatio(rawElongation, cable);
    tension = engagementRatio .* (k .* rawElongation + c .* relativeSpeed);
    tension = max(tension, 0.0);
    if isfinite(maxTension) && maxTension > 0 && tension > maxTension
        if localOptionalLogical(cable, {'break_enabled'}, false)
            tension = 0.0;
            isBroken = true;
        else
            tension = maxTension;
        end
    end
end

forceOnA = tension .* direction;
forceOnB = -forceOnA;

state = struct();
state.current_length = currentLength;
state.elongation = elongation;
state.tension = tension;
state.is_taut = tension > 0.0;
state.engagement_ratio = engagementRatio;
state.stiffness_npm = k;
state.damping_nsm = c;
state.axial_rate_mps = relativeSpeed;
state.is_broken = isBroken;
end

function row = localRow3(value)
row = reshape(double(value), 1, []);
row = [row, zeros(1, max(0, 3 - numel(row)))];
row = row(1:3);
end

function value = localCableLength(cable)
value = localOptionalPositive(cable, {'l0', 'l0_m', 'length_m'}, NaN);
if ~isfinite(value)
    error('fc_compute_cable_element_force:invalidCable', ...
        'Cable rest length must be provided as l0, l0_m, or length_m.');
end
end

function stiffness = localCableStiffness(cable, l0)
stiffness = localOptionalPositive(cable, {'k', 'stiffness_npm'}, NaN);
if isfinite(stiffness)
    return;
end
youngsModulus = localOptionalPositive(cable, {'E', 'youngs_modulus_pa'}, NaN);
area = localOptionalPositive(cable, {'A', 'area_m2'}, NaN);
if isfinite(youngsModulus) && isfinite(area)
    stiffness = youngsModulus .* area ./ max(l0, eps);
    return;
end
error('fc_compute_cable_element_force:invalidCable', ...
    'Cable stiffness must be provided as k/stiffness_npm or derived from E and A.');
end

function damping = localCableDamping(cable, stiffness)
damping = localOptionalNonNegative(cable, {'c', 'damping_nsm'}, NaN);
if isfinite(damping)
    return;
end
dampingGain = localOptionalNonNegative(cable, {'damping_gain'}, NaN);
if isfinite(dampingGain)
    damping = dampingGain .* stiffness;
else
    damping = 0.0;
end
end

function ratio = localCableEngagementRatio(elongation, cable)
smoothing = localOptionalNonNegative(cable, {'engagement_smoothing_m'}, 0.0);
if smoothing <= 0 || elongation >= smoothing
    ratio = 1.0;
    return;
end
normalized = max(0.0, min(1.0, elongation ./ max(smoothing, eps)));
ratio = normalized .* normalized .* (3.0 - 2.0 .* normalized);
end

function value = localOptionalPositive(inputStruct, names, defaultValue)
value = defaultValue;
for index = 1:numel(names)
    fieldName = names{index};
    if isfield(inputStruct, fieldName) && ~isempty(inputStruct.(fieldName))
        candidate = double(inputStruct.(fieldName));
        if isscalar(candidate) && isfinite(candidate) && candidate > 0
            value = candidate;
            return;
        end
    end
end
end

function value = localOptionalNonNegative(inputStruct, names, defaultValue)
value = defaultValue;
for index = 1:numel(names)
    fieldName = names{index};
    if isfield(inputStruct, fieldName) && ~isempty(inputStruct.(fieldName))
        candidate = double(inputStruct.(fieldName));
        if isscalar(candidate) && isfinite(candidate) && candidate >= 0
            value = candidate;
            return;
        end
    end
end
end

function value = localOptionalLogical(inputStruct, names, defaultValue)
value = defaultValue;
for index = 1:numel(names)
    fieldName = names{index};
    if isfield(inputStruct, fieldName) && ~isempty(inputStruct.(fieldName))
        value = logical(inputStruct.(fieldName));
        return;
    end
end
end
