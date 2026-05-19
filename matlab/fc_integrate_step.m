function nextState = fc_integrate_step(derivativeFn, state, currentTime, dt, integrator)
%FC_INTEGRATE_STEP Advance a state vector with Euler or RK4 integration.

method = lower(char(string(integrator)));
switch method
    case 'euler'
        k1 = derivativeFn(state, currentTime);
        nextState = state + dt .* k1;
    case 'rk4'
        k1 = derivativeFn(state, currentTime);
        k2 = derivativeFn(state + 0.5 .* dt .* k1, currentTime + 0.5 .* dt);
        k3 = derivativeFn(state + 0.5 .* dt .* k2, currentTime + 0.5 .* dt);
        k4 = derivativeFn(state + dt .* k3, currentTime + dt);
        nextState = state + (dt ./ 6.0) .* (k1 + 2 .* k2 + 2 .* k3 + k4);
    otherwise
        error('fc_integrate_step:unknownIntegrator', 'Unknown integrator "%s".', method);
end
end
