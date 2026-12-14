function tau = legGravityTorque3D(jointPosition, legMasses, linkLength, gravity)
%LEGGRAVITYTORQUE3D Gravity-holding torques of one or more 3-DOF legs.
%   jointPosition rows are [hipRoll hipPitch kneeAbsolute] in the hip-centered
%   body frame used by jointToLeg3D. The result tau rows are the actuator
%   torques [hipRoll hipPitchAbsolute kneeAbsolute] that hold the
%   thigh/shin/wheel segment weights against gravity with the hip fixed
%   (tau = +dU/dq, U = segment potential energy), in the actuator-torque sign
%   convention of legCommandToJointTorque3D.
%
%   For a stance leg, the static actuator torque is
%       tau = J.' * F + legGravityTorque3D(q)
%   where F is the downward foot force on the ground, including the leg's own
%   segment weight (the ground carries it). For a swing leg F = 0.

if nargin < 3 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 4 || isempty(gravity)
    gravity = 9.80665;
end
if size(jointPosition, 2) ~= 3
    error('legGravityTorque3D:invalidJointData', ...
        'joint data must have [hipRoll hipPitch kneeAbsolute] columns.');
end
nLeg = size(jointPosition, 1);
tau = zeros(nLeg, 3);
for k = 1:nLeg
    q = jointPosition(k, :);
    epsq = 1e-7;
    for j = 1:3
        qp = q;
        qm = q;
        qp(j) = qp(j) + epsq;
        qm(j) = qm(j) - epsq;
        tau(k, j) = (legPotentialEnergy(qp, legMasses, linkLength, gravity) ...
            - legPotentialEnergy(qm, legMasses, linkLength, gravity)) / (2 * epsq);
    end
end
end

function u = legPotentialEnergy(q, legMasses, linkLength, gravity)
%LEGPOTENTIALENERGY Sum of segment gravitational potential energies.
qr = q(1);
q1 = q(2);
q2 = q(3);
cr = cos(qr);
l = linkLength;
zKnee0 = -l * cos(q1);
zKnee = cr * zKnee0;
z0 = -l * (cos(q1) + cos(q2));
zFoot = cr * z0;
zThigh = 0.5 * zKnee;
zShin = 0.5 * (zKnee + zFoot);
zWheel = zFoot;
u = gravity * (legMasses.thigh * zThigh + legMasses.shin * zShin + legMasses.wheelUnit * zWheel);
end
