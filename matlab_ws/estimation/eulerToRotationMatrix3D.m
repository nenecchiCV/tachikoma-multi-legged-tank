function R = eulerToRotationMatrix3D(euler)
%EULERTOROTATIONMATRIX3D Rotation matrix from body to world coordinates.
%   euler = [roll; pitch; yaw]. Roll and yaw are positive about the body x
%   and world z axes. Pitch is positive nose-up, matching the planar MIL
%   theta convention. Vectors are x forward, y left, z up.

roll = euler(1);
pitch = euler(2);
yaw = euler(3);
cr = cos(roll);
sr = sin(roll);
cp = cos(pitch);
sp = sin(pitch);
cy = cos(yaw);
sy = sin(yaw);

Rx = [1, 0, 0; 0, cr, -sr; 0, sr, cr];
RyNoseUp = [cp, 0, -sp; 0, 1, 0; sp, 0, cp];
Rz = [cy, -sy, 0; sy, cy, 0; 0, 0, 1];
R = Rz * RyNoseUp * Rx;
end
