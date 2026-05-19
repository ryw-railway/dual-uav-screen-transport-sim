function command = fc_anti_swing_compensate(angleRad, angleRateRadS, mode, gains)
%FC_ANTI_SWING_COMPENSATE Compute swing damping compensation.

if strcmp(mode, 'none')
    command = 0;
    return;
end

kp = gains.swing_kp;
kd = gains.swing_kd;

if strcmp(mode, 'lqr')
    command = -(1.8 * kp * angleRad + 2.4 * kd * angleRateRadS);
else
    command = -(2.0 * kp * angleRad + 2.8 * kd * angleRateRadS);
    barrier = max(0.1, 1.0 - min(abs(angleRad) / 0.7, 0.95));
    command = command / barrier;
end

command = max(min(command, 3.0), -3.0);
end
