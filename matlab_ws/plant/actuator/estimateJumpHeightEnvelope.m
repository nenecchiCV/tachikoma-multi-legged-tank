function out = estimateJumpHeightEnvelope(variant, includeLegMass)
%ESTIMATEJUMPHEIGHTENVELOPE Re-estimate case-A jump height with a QDD envelope.
%   A single equivalent leg supports one quarter of the robot mass. Leg segment
%   velocities from the two-link geometry are optionally included as added
%   kinetic-energy-equivalent mass.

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
mass = skeleton.massTotalWithShell / 4;
if includeLegMass
    lm = skeleton.legMasses;
    alpha0 = acos((r0 + rMax) / (4 * l));
    dxdr = -cos(alpha0) / (4 * sin(alpha0));
    mass = mass + lm.thigh * (dxdr^2 + 0.25^2) + ...
        lm.shin * (dxdr^2 + 0.75^2) + 0.5 * lm.wheelUnit;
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
    acc = (force - mass * g) / mass;
    v = v + acc * dt;
    r = r + v * dt;
end
ballistic = max(v, 0)^2 / (2 * g);
out = struct('variant', p.id, 'includeLegMass', includeLegMass, ...
    'massPerLeg', mass, 'liftoffRadius', r, 'liftoffSpeed', v, ...
    'pushRise', r - r0, 'ballisticRise', ballistic, ...
    'centerRise', r - r0 + ballistic);
end
