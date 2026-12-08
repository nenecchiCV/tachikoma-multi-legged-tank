function [tauStateNext, info] = qddActuatorStep(tauState, tauCmd, omega, dt, p)
%QDDACTUATORSTEP Rate-independent fixed-step QDD actuator output update.

tauLimit = qddTorqueEnvelope(p, omega);
tauCmdLimited = min(max(tauCmd, -tauLimit), tauLimit);
tauStateNext = tauState + (tauCmdLimited - tauState) * dt / (p.responseTime + dt);
loss = p.coulombFriction * tanh(omega / 0.02) + p.viscousFriction * omega;
tauOutput = tauStateNext - loss;
info = struct('tauCmdLimited', tauCmdLimited, 'tauLimit', tauLimit, ...
    'tauOutput', tauOutput, 'power', tauOutput * omega, ...
    'saturated', abs(abs(tauCmd) - tauLimit) > 1e-12);
end
