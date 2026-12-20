function s = unpackPlanarMultibodySensors(v)
%UNPACKPLANARMULTIBODYSENSORS Decode the planar multibody raw sensor vector.
%   Simulation x is forward and simulation y is upward. Contact forces are
%   columns [frontLower frontStep rearLower rearStep], each in simulation xyz.

s = struct();
s.bodyPlanar = v(1:6);
s.jointPosition = v(7:10);
s.jointVelocity = v(11:16);
s.footTransform = v(17:24);
s.contactForce = reshape(v(25:36), 3, 4);
s.pairTorque = v(37:42);
s.pairPower = v(43:48);
s.actuatorTorqueLimit = v(49:54);
s.bodyAcceleration = v(55:57);
if numel(v) >= 69
    s.frictionForce = reshape(v(58:69), 3, 4);
else
    s.frictionForce = zeros(3, 4);
end
end
