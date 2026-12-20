function RRobot = simToRobotRotation3D(RSim)
%SIMTOROBOTROTATION3D Convert a body-to-world rotation between coordinate conventions.
%   Both world and model-body vector coordinates are relabeled by S, hence
%   RRobot = S * RSim * S.'.

S = [1, 0, 0; 0, 0, -1; 0, 1, 0];
RRobot = S * RSim * S.';
end
