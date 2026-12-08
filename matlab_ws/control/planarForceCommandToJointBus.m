function cmd = planarForceCommandToJointBus(u, jointPosition, linkLength, wheelRadius)
%PLANARFORCECOMMANDTOJOINTBUS Convert reduced pair forces to 4-leg torque-bus values.
%   u is [frontP; rearP; frontT; rearT; frontFw; rearFw]. jointPosition rows
%   are [hipPitch kneeAbsolute] for the front and rear effective legs. The
%   conversion divides pair forces across two physical legs and duplicates the
%   resulting per-leg actuator commands into left/right bus elements.

if nargin < 3 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 4 || isempty(wheelRadius)
    wheelRadius = 0.03;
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
        linkLength, wheelRadius, 2);
    pairInfo{k} = c;
    rows = k + [0, 1];
    % Effective rows are front pair [1 2] and rear pair [3 4], not adjacent
    % rows when k=2. Correct them explicitly below.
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
