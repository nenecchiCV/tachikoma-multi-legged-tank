function cmd = legCommandToJointTorque3D(P, T, L, Fw, jointPosition, euler, linkLength, wheelRadius)
%LEGCOMMANDTOJOINTTORQUE3D Convert per-leg world-frame forces to 3-D joint torques.
%   P is positive as a downward foot force, T is positive forward in world x,
%   and L is positive toward world y-left. jointPosition rows are
%   [hipRoll hipPitch kneeAbsolute]. Euler is [roll; pitch; yaw], with pitch
%   positive nose-up. The Jacobian transpose maps the resulting body-frame
%   force into hip-roll, hip-pitch, and knee-absolute actuator torques.

if nargin < 6 || isempty(euler)
    euler = zeros(3, 1);
end
if nargin < 7 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 8 || isempty(wheelRadius)
    wheelRadius = 0.03;
end

P = P(:);
T = T(:);
L = L(:);
Fw = Fw(:);
nLeg = size(jointPosition, 1);
if ~isequal(numel(P), nLeg, numel(T), nLeg, numel(L), nLeg, numel(Fw), nLeg)
    error('legCommandToJointTorque3D:sizeMismatch', ...
        'P, T, L, and Fw must have one row per jointPosition row.');
end

R = eulerToRotationMatrix3D(euler);
leg = jointToLeg3D(jointPosition, zeros(nLeg, 3), linkLength);
tau = zeros(nLeg, 3);
forceBody = zeros(nLeg, 3);
forceWorldCmd = zeros(nLeg, 3);
for k = 1:nLeg
    fWorld = [T(k); L(k); -P(k)];
    fBody = R.' * fWorld;
    tau(k, :) = (leg.jacobian(:, :, k).' * fBody).';
    forceWorldCmd(k, :) = fWorld.';
    forceBody(k, :) = fBody.';
end

cmd = struct();
cmd.hipRollTorque = tau(:, 1);
cmd.hipPitchTorque = tau(:, 2);
cmd.kneeTorque = tau(:, 3);
cmd.wheelTorque = Fw * wheelRadius;
cmd.jointTorque = tau;
cmd.forceWorld = forceWorldCmd;
cmd.forceBody = forceBody;
cmd.euler = euler;
cmd.linkLength = linkLength;
cmd.wheelRadius = wheelRadius;
end
