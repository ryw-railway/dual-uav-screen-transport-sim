function tests = test_app_playback_step
tests = functiontests(localfunctions);
end

function testSpeedFactorChangesFrameAdvance(testCase)
[halfIndex, ~, halfStop] = fc_app_playback_step(10, 100, 0.05, 0.20, 0.5, 0.0);
[normalIndex, ~, normalStop] = fc_app_playback_step(10, 100, 0.05, 0.20, 1.0, 0.0);
[doubleIndex, ~, doubleStop] = fc_app_playback_step(10, 100, 0.05, 0.20, 2.0, 0.0);
[quadIndex, ~, quadStop] = fc_app_playback_step(10, 100, 0.05, 0.20, 4.0, 0.0);

verifyLessThan(testCase, halfIndex, normalIndex);
verifyGreaterThan(testCase, doubleIndex, normalIndex);
verifyGreaterThan(testCase, quadIndex, doubleIndex);
verifyFalse(testCase, halfStop);
verifyFalse(testCase, normalStop);
verifyFalse(testCase, doubleStop);
verifyFalse(testCase, quadStop);
end

function testFractionalFrameAccumulatorPreventsSlowSpeedStall(testCase)
[firstIndex, firstRemainder, firstStop] = fc_app_playback_step(5, 30, 0.05, 0.08, 0.5, 0.0);
[secondIndex, secondRemainder, secondStop] = fc_app_playback_step(firstIndex, 30, 0.05, 0.08, 0.5, firstRemainder);

verifyEqual(testCase, firstIndex, 5);
verifyGreaterThan(testCase, firstRemainder, 0.0);
verifyEqual(testCase, secondIndex, 6);
verifyGreaterThanOrEqual(testCase, secondRemainder, 0.0);
verifyFalse(testCase, firstStop);
verifyFalse(testCase, secondStop);
end

function testPlaybackStopsAtLastFrame(testCase)
[nextIndex, remainder, shouldStop] = fc_app_playback_step(28, 30, 0.05, 0.30, 4.0, 0.0);

verifyEqual(testCase, nextIndex, 30);
verifyEqual(testCase, remainder, 0.0);
verifyTrue(testCase, shouldStop);
end

function testFrameAdvanceCanBeCappedForSmoothUiPlayback(testCase)
[nextIndex, remainder, shouldStop] = fc_app_playback_step(10, 100, 0.05, 0.30, 1.0, 0.0, 1);

verifyEqual(testCase, nextIndex, 11);
verifyEqual(testCase, remainder, 0.0);
verifyFalse(testCase, shouldStop);
end

