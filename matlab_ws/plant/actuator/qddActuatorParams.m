function p = qddActuatorParams(variant)
%QDDACTUATORPARAMS Parameters for candidate QDD leg actuators.
%   VARIANT is "GIM8108-8" (A-4, default) or "GIM6010-8" (A-2).

if nargin < 1 || isempty(variant)
    variant = "GIM8108-8";
end
switch upper(string(variant))
    case "GIM8108-8"
        p = struct('id', "GIM8108-8", 'peakTorque', 22.0, 'continuousTorque', 7.5, ...
            'noLoadSpeedRpm', 320.0, 'mass', 0.375, 'gearRatio', 8.0, 'voltage', 48.0, ...
            'powerLimit', 260.0);
    case "GIM6010-8"
        p = struct('id', "GIM6010-8", 'peakTorque', 11.0, 'continuousTorque', 5.0, ...
            'noLoadSpeedRpm', 420.0, 'mass', 0.388, 'gearRatio', 8.0, 'voltage', 48.0, ...
            'powerLimit', 200.0);
    otherwise
        error('qddActuatorParams:unknownVariant', 'Unknown actuator variant %s.', variant);
end
p.noLoadSpeed = p.noLoadSpeedRpm * 2 * pi / 60;
p.cornerSpeedFraction = 0.45;
p.cornerSpeed = p.cornerSpeedFraction * p.noLoadSpeed;
p.responseTime = 0.004;
p.rotorInertiaOutput = 5.0e-3;
p.coulombFriction = 0.05;
p.viscousFriction = 4.0e-3;
p.voltageDerating = 0.92;
p.efficiency = 0.80;
end
