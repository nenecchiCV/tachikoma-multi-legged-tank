function leg = jointToEquivalentLeg(jointPosition, jointVelocity, linkLength)
%JOINTTOEQUIVALENTLEG Convert planar joint encoders to equivalent leg states.
%   jointPosition rows are legs. Two columns are [hipPitch kneeAbsolute];
%   three or more columns are interpreted as [hipRoll hipPitch kneeAbsolute].
%   Positive angles rotate the corresponding link forward from the downward
%   vertical. Positions are in the hip-centered body x/z frame, z positive up.

if nargin < 2 || isempty(jointVelocity)
    jointVelocity = zeros(size(jointPosition));
end
if nargin < 3 || isempty(linkLength)
    linkLength = 0.20;
end

q = planarJointColumns(jointPosition);
qdot = planarJointColumns(jointVelocity);
nLeg = size(q, 1);
l = linkLength;

q1 = q(:, 1);
q2 = q(:, 2);
q1dot = qdot(:, 1);
q2dot = qdot(:, 2);

x = l * (sin(q1) + sin(q2));
z = -l * (cos(q1) + cos(q2));
xdot = l * (cos(q1) .* q1dot + cos(q2) .* q2dot);
zdot = l * (sin(q1) .* q1dot + sin(q2) .* q2dot);

r = max(hypot(x, z), 1e-9);
lenRate = (x .* xdot + z .* zdot) ./ r;
angRate = (-z .* xdot + x .* zdot) ./ (r.^2);

jacobian = zeros(2, 2, nLeg);
jacobian(1, 1, :) = l * cos(q1);
jacobian(1, 2, :) = l * cos(q2);
jacobian(2, 1, :) = l * sin(q1);
jacobian(2, 2, :) = l * sin(q2);

leg = struct();
leg.length = r;
leg.angle = atan2(x, -z);
leg.lengthRate = lenRate;
leg.angleRate = angRate;
leg.footPositionBody = [x, z];
leg.footVelocityBody = [xdot, zdot];
leg.jacobian = jacobian;
leg.jacobianDeterminant = reshape(l^2 * sin(q2 - q1), [], 1);
leg.singularityMeasure = abs(sin(q2 - q1));
leg.nearSingular = leg.singularityMeasure < 1e-3;
leg.linkLength = linkLength;
leg.angleConvention = "hipPitch and kneeAbsolute are positive forward from downward vertical";
end

function q = planarJointColumns(jointData)
if size(jointData, 2) >= 3
    q = jointData(:, 2:3);
elseif size(jointData, 2) == 2
    q = jointData;
else
    error('jointToEquivalentLeg:invalidJointData', ...
        'joint data must have [hipPitch kneeAbsolute] or [hipRoll hipPitch kneeAbsolute] columns.');
end
end
