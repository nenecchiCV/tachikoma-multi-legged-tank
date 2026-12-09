function cmd = planarForceCommandToJointBus(u, jointPosition, linkLength, wheelRadius, pitch)
%PLANARFORCECOMMANDTOJOINTBUS Convert reduced pair forces to 4-leg torque-bus values.
%   u is [frontP; rearP; frontT; rearT; frontFw; rearFw]. jointPosition rows
%   are [hipPitch kneeAbsolute] for the front and rear effective legs. The
%   conversion divides pair forces across two physical legs and duplicates the
%   resulting per-leg actuator commands into left/right bus elements. P and T
%   are world-frame vertical/horizontal foot forces as in the reduced-order
%   MIL; they are rotated into each hip-centered body frame by the body pitch
%   PITCH (default 0) before the Jacobian transpose.

if nargin < 3 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 4 || isempty(wheelRadius)
    wheelRadius = 0.03;
end
if nargin < 5 || isempty(pitch)
    pitch = 0.0;
end
if numel(u) ~= 6 || size(jointPosition, 1) ~= 2
    error('planarForceCommandToJointBus:sizeMismatch', ...
        'u must have six elements and jointPosition must have front/rear rows.');
end

cmd = struct();
cmd.hipRollTorqueCmd = zeros(4, 1);
cmd.hipPitchTorqueCmd = zeros(4, 1);
cmd.kneeTorqueCmd = zeros(4, 1);
cmd.wheelTorqueCmd = zeros(4, 1);
pairInfo = cell(2, 1);
for k = 1:2
    c = legCommandToJointTorque(u(k), u(k+2), u(k+4), jointPosition(k, :), ...
        linkLength, wheelRadius, 2, pitch, "world");
    pairInfo{k} = c;
    % Effective rows are front pair [1 2] and rear pair [3 4].
    if k == 1
        rows = [1, 2];
    else
        rows = [3, 4];
    end
    cmd.hipPitchTorqueCmd(rows) = c.hipPitchTorque(1);
    cmd.kneeTorqueCmd(rows) = c.kneeTorque(1);
    cmd.wheelTorqueCmd(rows) = c.wheelTorque(1);
end
cmd.frontPair = pairInfo{1};
cmd.rearPair = pairInfo{2};
end
