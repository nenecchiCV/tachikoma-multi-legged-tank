function jointPosition = legInverseKinematics3D(footPosition, linkLength, elbowSign)
%LEGINVERSEKINEMATICS3D Inverse kinematics of the equal-link 3-DOF leg.
%   footPosition rows are hip-centered body-frame vectors in x-forward,
%   y-left, z-up coordinates. elbowSign is +1 for front knees and -1 for rear
%   knees. Positions outside the equal-link workspace are radially clipped.

if nargin < 2 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 3 || isempty(elbowSign)
    elbowSign = ones(size(footPosition, 1), 1);
end

nLeg = size(footPosition, 1);
jointPosition = zeros(nLeg, 3);
rMax = 2 * linkLength;
for k = 1:nLeg
    x = footPosition(k, 1);
    y = footPosition(k, 2);
    z = footPosition(k, 3);
    downRadial = hypot(y, z);
    r = hypot(x, downRadial);
    rUse = min(max(r, 1e-6), rMax);
    alpha = acos(min(max(rUse / rMax, 0), 1));
    phi = atan2(x, downRadial);
    signUse = sign(elbowSign(min(k, numel(elbowSign))));
    if signUse == 0
        signUse = 1;
    end
    roll = atan2(y, -z);
    jointPosition(k, :) = [roll, phi + signUse * alpha, phi - signUse * alpha];
end
end
