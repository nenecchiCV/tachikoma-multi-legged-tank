function xNext = framePlantStep(x, u, dt, p)
%FRAMEPLANTSTEP Advance the plant state with one fixed-step RK4 update.

[k1, ~] = framePlantDeriv(x, u, p);
[k2, ~] = framePlantDeriv(x + 0.5 * dt * k1, u, p);
[k3, ~] = framePlantDeriv(x + 0.5 * dt * k2, u, p);
[k4, ~] = framePlantDeriv(x + dt * k3, u, p);
xNext = x + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
end
