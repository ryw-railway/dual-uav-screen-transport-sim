function [tensions, diagnostics] = fc_allocate_tensions(verticalForceN, cableCount, minTensionN, maxTensionN, lateralBias)
%FC_ALLOCATE_TENSIONS Weighted bounded tension allocation.

if nargin < 5 || isempty(lateralBias)
    lateralBias = zeros(1, cableCount);
end

if cableCount <= 0
    error('fc_allocate_tensions:invalidInput', 'cableCount must be positive.');
end
if numel(lateralBias) ~= cableCount
    error('fc_allocate_tensions:invalidInput', 'lateralBias length must match cableCount.');
end
if minTensionN > maxTensionN
    error('fc_allocate_tensions:invalidInput', 'minTensionN must be less than or equal to maxTensionN.');
end
if verticalForceN < minTensionN * cableCount || verticalForceN > maxTensionN * cableCount
    error('fc_allocate_tensions:infeasible', ...
        'Vertical force %.6g N is outside feasible cable bounds [%.6g, %.6g] N.', ...
        verticalForceN, minTensionN * cableCount, maxTensionN * cableCount);
end

lateralBias = reshape(lateralBias, 1, []);
base = verticalForceN / cableCount;
normalized = lateralBias - mean(lateralBias);
scale = min(base * 0.2, maxTensionN * 0.1);
tensions = base + scale * normalized;
tensions = min(max(tensions, minTensionN), maxTensionN);

deficit = verticalForceN - sum(tensions);
guard = 0;

while abs(deficit) > 1e-9 && guard < 1000
    updated = false;
    for index = 1:cableCount
        if deficit > 0
            room = maxTensionN - tensions(index);
            delta = min(room, deficit);
        else
            room = tensions(index) - minTensionN;
            delta = -min(room, -deficit);
        end

        if abs(delta) > 0
            tensions(index) = tensions(index) + delta;
            deficit = deficit - delta;
            updated = true;
        end

        if abs(deficit) <= 1e-9
            break;
        end
    end

    if ~updated
        error('fc_allocate_tensions:infeasible', 'Unable to satisfy tension constraints.');
    end
    guard = guard + 1;
end

diagnostics = struct();
diagnostics.feasible = true;
diagnostics.deficit_n = verticalForceN - sum(tensions);
diagnostics.mean_tension_n = mean(tensions);
diagnostics.min_tension_n = min(tensions);
diagnostics.max_tension_n = max(tensions);
diagnostics.saturated_count = sum(tensions <= minTensionN + 1e-9 | tensions >= maxTensionN - 1e-9);
end
