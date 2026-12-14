function euler = rotationMatrixToEuler3D(R)
%ROTATIONMATRIXTOEULER3D Extract [roll; pitch; yaw] from a body-to-world rotation.
%   The convention matches eulerToRotationMatrix3D: pitch is positive
%   nose-up in x-forward/y-left/z-up coordinates.

s = min(max(R(3, 1), -1), 1);
pitch = asin(s);
roll = atan2(R(3, 2), R(3, 3));
yaw = atan2(R(2, 1), R(1, 1));
euler = [roll; pitch; yaw];
end
