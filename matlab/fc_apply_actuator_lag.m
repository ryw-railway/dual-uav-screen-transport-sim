function actual = fc_apply_actuator_lag(previous, command, dt, timeConstant)
%FC_APPLY_ACTUATOR_LAG Apply first-order actuator lag to thrust and torque.

if nargin < 4 || isempty(timeConstant)
    timeConstant = 0.0;
end
if timeConstant <= 0
    alpha = 1.0;
else
    alpha = max(0.0, min(1.0, dt / timeConstant));
end

actual = struct();
actual.thrust_n = previous.thrust_n + alpha * (command.thrust_n - previous.thrust_n);
actual.torque_nm = reshape(previous.torque_nm, 1, []) + alpha * (reshape(command.torque_nm, 1, []) - reshape(previous.torque_nm, 1, []));
end
