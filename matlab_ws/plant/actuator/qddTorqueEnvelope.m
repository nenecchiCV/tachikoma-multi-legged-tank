function tauMax = qddTorqueEnvelope(p, omega)
%QDDTORQUEENVELOPE Positive torque magnitude available at output speed OMEGA.
%   The envelope is flat at peak torque up to the corner speed, decreases
%   linearly to zero at no-load speed, and is further limited by power.

w = abs(omega);
if w <= p.cornerSpeed
    tauIdeal = p.peakTorque;
elseif w >= p.noLoadSpeed
    tauIdeal = 0.0;
else
    tauIdeal = p.peakTorque * (p.noLoadSpeed - w) / (p.noLoadSpeed - p.cornerSpeed);
end
tauPower = p.powerLimit / max(w, 1e-9);
tauMax = p.voltageDerating * min(tauIdeal, tauPower);
end
