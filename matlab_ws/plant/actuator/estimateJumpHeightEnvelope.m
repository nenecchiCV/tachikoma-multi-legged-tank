function out = estimateJumpHeightEnvelope(variant, includeLegMass)
%ESTIMATEJUMPHEIGHTENVELOPE Re-estimate case-A jump height with a QDD envelope.
%   A single equivalent leg supports one quarter of the robot mass. With
%   INCLUDELEGMASS, the leg segments inside that quarter are replaced by their
%   kinetic-energy-equivalent mass for stance push-off (wheel fixed on the
%   ground): the thigh CoM rises at 0.75*rDot, the shin CoM at 0.25*rDot, both
%   move horizontally at dx/dr*rDot, and the wheel unit stays at rest. Gravity
%   uses the matching potential-energy equivalent weight. At lift-off the
%   wheel and leg segments are jerked up to body speed (momentum conserved),
%   and the ballistic rise uses that common speed.

if nargin < 1 || isempty(variant)
    variant = "GIM8108-8";
end
if nargin < 2 || isempty(includeLegMass)
    includeLegMass = false;
end
p = qddActuatorParams(variant);
skeleton = tachikomaSkeletonParams();
r0 = skeleton.planar.legMin;
rMax = skeleton.planar.legMax;
l = skeleton.geometry.thighLength;
massQuarter = skeleton.massTotalWithShell / 4;
mass = massQuarter;          % inertial (kinetic-energy-equivalent) mass
gravityMass = massQuarter;   % potential-energy-equivalent mass
if includeLegMass
    lm = skeleton.legMasses;
    upperMass = massQuarter - lm.thigh - lm.shin - lm.wheelUnit;
    alpha0 = acos((r0 + rMax) / (4 * l));
    dxdr = -cos(alpha0) / (4 * sin(alpha0));
    mass = upperMass + lm.thigh * (dxdr^2 + 0.75^2) + ...
        lm.shin * (dxdr^2 + 0.25^2);
    gravityMass = upperMass + 0.75 * lm.thigh + 0.25 * lm.shin;
end

r = r0;
v = 0.0;
dt = 2e-5;
g = 9.81;
while r < rMax && v >= 0
    qmap = parallelKneeActuatorMap(r, v, l);
    tau = qddTorqueEnvelope(p, abs(qmap.motorSpeed));
    force = tau * qmap.forcePerMotorTorque;
    force = force * p.efficiency;
    acc = (force - gravityMass * g) / mass;
    v = v + acc * dt;
    r = r + v * dt;
end
% Leg segment momentum at lift-off equals gravityMass * v (same 0.75/0.25
% factors); the whole quarter then flies at the common speed.
vFlight = v * gravityMass / massQuarter;
ballistic = max(vFlight, 0)^2 / (2 * g);
out = struct('variant', p.id, 'includeLegMass', includeLegMass, ...
    'massPerLeg', mass, 'liftoffRadius', r, 'liftoffSpeed', v, ...
    'flightSpeed', vFlight, ...
    'pushRise', r - r0, 'ballisticRise', ballistic, ...
    'centerRise', r - r0 + ballistic);
end
