function [nextIndex, remainderSeconds, shouldStop] = fc_app_playback_step(currentIndex, frameCount, sampleDtSeconds, elapsedSeconds, speedFactor, remainderSeconds)
%FC_APP_PLAYBACK_STEP Convert wall-clock playback time into animation frames.

currentIndex = max(1, round(double(currentIndex)));
frameCount = max(1, round(double(frameCount)));
sampleDtSeconds = max(double(sampleDtSeconds), eps);
elapsedSeconds = max(double(elapsedSeconds), 0.0);
speedFactor = max(double(speedFactor), 0.0);
remainderSeconds = max(double(remainderSeconds), 0.0);

playbackSeconds = elapsedSeconds .* speedFactor + remainderSeconds;
frameAdvance = floor(playbackSeconds ./ sampleDtSeconds);
remainderSeconds = playbackSeconds - frameAdvance .* sampleDtSeconds;

nextIndex = min(frameCount, currentIndex + frameAdvance);
shouldStop = nextIndex >= frameCount && frameAdvance > 0;
if shouldStop
    remainderSeconds = 0.0;
end
end

