function vRobot = simToRobotVector3D(vSim)
%SIMTOROBOTVECTOR3D Convert simulation x-forward/y-up/z-right coordinates.
%   Robot coordinates are x-forward/y-left/z-up. The transform is a proper
%   rotation, so it applies to free vectors in either world or body frames.

S = [1, 0, 0; 0, 0, -1; 0, 1, 0];
vRobot = S * vSim(:);
end
