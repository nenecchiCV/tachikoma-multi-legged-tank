function leg = jointToLeg3D(jointPosition, jointVelocity, linkLength)
%JOINTTOLEG3D Forward kinematics of one or more 3-DOF Tachikoma legs.
%   jointPosition rows are [hipRoll hipPitch kneeAbsolute]. Positive roll
%   swings the foot toward body-left, and positive pitch/knee angles rotate
%   links forward from the downward vertical. Positions and velocities are
%   expressed in the hip-centered body frame (x forward, y left, z up).

if nargin < 2 || isempty(jointVelocity)
    jointVelocity = zeros(size(jointPosition));
end
if nargin < 3 || isempty(linkLength)
    linkLength = 0.20;
end
if size(jointPosition, 2) ~= 3 || size(jointVelocity, 2) ~= 3
    error('jointToLeg3D:invalidJointData', ...
        'joint data must have [hipRoll hipPitch kneeAbsolute] columns.');
end

nLeg = size(jointPosition, 1);
l = linkLength;
position = zeros(nLeg, 3);
velocity = zeros(nLeg, 3);
jacobian = zeros(3, 3, nLeg);
for k = 1:nLeg
    qr = jointPosition(k, 1);
    q1 = jointPosition(k, 2);
    q2 = jointPosition(k, 3);
    qd = jointVelocity(k, :).';

    cr = cos(qr);
    sr = sin(qr);
    x0 = l * (sin(q1) + sin(q2));
    z0 = -l * (cos(q1) + cos(q2));

    x = x0;
    y = -sr * z0;
    z = cr * z0;
    position(k, :) = [x, y, z];

    J = zeros(3, 3);
    J(:, 1) = [0; -cr * z0; -sr * z0];
    J(:, 2) = [l * cos(q1); -sr * l * sin(q1); cr * l * sin(q1)];
    J(:, 3) = [l * cos(q2); -sr * l * sin(q2); cr * l * sin(q2)];
    jacobian(:, :, k) = J;
    velocity(k, :) = (J * qd).';
end

len = max(sqrt(sum(position.^2, 2)), 1e-9);
lenRate = sum(position .* velocity, 2) ./ len;

leg = struct();
leg.position = position;
leg.velocity = velocity;
leg.jacobian = jacobian;
leg.length = len;
leg.lengthRate = lenRate;
leg.forwardAngle = atan2(position(:, 1), -position(:, 3));
leg.lateralAngle = atan2(position(:, 2), -position(:, 3));
leg.forwardAngleRate = zeros(nLeg, 1);
leg.lateralAngleRate = zeros(nLeg, 1);
for k = 1:nLeg
    x = position(k, 1);
    y = position(k, 2);
    z = position(k, 3);
    xd = velocity(k, 1);
    yd = velocity(k, 2);
    zd = velocity(k, 3);
    leg.forwardAngleRate(k) = (-z * xd + x * zd) / max(x^2 + z^2, 1e-12);
    leg.lateralAngleRate(k) = (-z * yd + y * zd) / max(y^2 + z^2, 1e-12);
end
leg.linkLength = linkLength;
end
