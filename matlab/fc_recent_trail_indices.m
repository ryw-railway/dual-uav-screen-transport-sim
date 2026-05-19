function indices = fc_recent_trail_indices(time, currentIndex, durationS)
%FC_RECENT_TRAIL_INDICES Return indices inside a recent trail time window.

if nargin < 3 || isempty(durationS)
    durationS = 2.0;
end
if isempty(time)
    indices = [];
    return;
end

currentIndex = max(1, min(currentIndex, numel(time)));
durationS = max(0, durationS);
currentTime = time(currentIndex);
indices = find(time >= currentTime - durationS & time <= currentTime);
end
