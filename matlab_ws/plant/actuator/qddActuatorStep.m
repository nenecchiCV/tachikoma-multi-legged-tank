function [tauStateNext, info] = qddActuatorStep(tauState, tauCmd, omega, dt, p, frictionScale)
%QDDACTUATORSTEP Rate-independent fixed-step QDD actuator output update.
%   FRICTIONSCALE multiplies the output-side Coulomb and viscous loss terms.

if nargin < 6 || isempty(frictionScale)
    frictionScale = 1.0;
end

tauLimit = qddTorqueEnvelope(p, omega);
tauCmdLimited = min(max(tauCmd, -tauLimit), tauLimit);
tauStateNext = tauState + (tauCmdLimited - tauState) * dt / (p.responseTime + dt);
loss = frictionScale * (p.coulombFriction * tanh(omega / 0.02) + p.viscousFriction * omega);
tauOutput = tauStateNext - loss;
info = struct('tauCmdLimited', tauCmdLimited, 'tauLimit', tauLimit, ...
    'tauOutput', tauOutput, 'power', tauOutput * omega, ...
    'saturated', abs(tauCmd) > tauLimit + 1e-12);
end
