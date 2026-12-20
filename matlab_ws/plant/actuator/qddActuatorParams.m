function p = qddActuatorParams(variant)
%QDDACTUATORPARAMS Parameters for candidate QDD leg and wheel actuators.
%   VARIANT is "GIM8108-8" (A-4, default), "GIM6010-8" (A-2), or
%   "GM3506-2Hub" or "RepeatMax24-27Hub" (wheel hub units).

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
    case {"GM3506-2HUB", "TACHIKOMA-HUB", "TACHIKOMAHUB"}
        % GM3506-class outer-rotor BLDC (64 g, no encoder) integrated in the
        % 60 mm wheel with a compact 2:1 reduction and magnetic encoder. The
        % output-side continuous torque uses the upper half of the published
        % 600--1000 g cm/1 A motor torque range and 80--85% transmission
        % efficiency. The short-time peak assumes a 3 A FOC phase-current
        % limit; it is used only for acceleration/landing transients.
        p = struct('id', "GM3506-2Hub", 'peakTorque', 0.40, 'continuousTorque', 0.15, ...
            'noLoadSpeedRpm', 1100.0, 'mass', 0.085, 'gearRatio', 2.0, 'voltage', 16.0, ...
            'powerLimit', 25.0);
    case {"REPEATMAX24-27HUB", "REPEATMAX24HUB", "BLDC24-27HUB"}
        % 24 mm-class high-power BLDC plus a 27:1 all-metal planetary
        % reduction, represented by the Repeat Max 2006/2100 KV drive unit.
        % The catalog unit is 66 g before the magnetic encoder, wiring, and
        % wheel-hub interface; the model reserves 85 g per wheel unit. Torque
        % and power are conservative output-side continuous/short-time values
        % for a 4S supply rather than stall specifications.
        p = struct('id', "RepeatMax24-27Hub", 'peakTorque', 1.50, 'continuousTorque', 0.60, ...
            'noLoadSpeedRpm', 1151.0, 'mass', 0.085, 'gearRatio', 27.0, 'voltage', 14.8, ...
            'powerLimit', 100.0);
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
if strcmpi(char(p.id), 'GM3506-2Hub')
    p.responseTime = 0.003;
    p.rotorInertiaOutput = 2.0e-4;
    % Output-side hub-unit loss. At 2 m/s (66.7 rad/s wheel speed) this is
    % 0.039 N m/wheel, or 5.2 N total traction loss for four driven wheels.
    p.coulombFriction = 0.012;
    p.viscousFriction = 4.0e-4;
elseif strcmpi(char(p.id), 'RepeatMax24-27Hub')
    p.responseTime = 0.005;
    p.rotorInertiaOutput = 1.5e-2;
    % Output-side planetary-drive loss including gearbox grease, seals, and hub
    % bearings. At 2 m/s this is 0.222 N m/wheel; the high-power drive unit
    % still meets the slope torque budget.
    p.coulombFriction = 0.095;
    p.viscousFriction = 1.9e-3;
end
p.voltageDerating = 0.92;
p.efficiency = 0.80;
end
