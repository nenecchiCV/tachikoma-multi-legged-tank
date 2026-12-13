function cmd = fourLegForceCommandToJointBus(forceCmd, jointPosition, jointVelocity, euler, linkLength, wheelRadius, cp)
%FOURLEGFORCECOMMANDTOJOINTBUS Convert independent leg forces to torque-bus commands.
%   forceCmd contains per-leg extension/horizontal/lateral/wheel forces in
%   world-frame high-level coordinates. The force-to-torque conversion uses
%   the full 3-D leg Jacobian. A direct hip-roll PD overlay keeps the neutral
%   stance width using measured joint position and velocity.

if nargin < 5 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 6 || isempty(wheelRadius)
    wheelRadius = 0.03;
end
if nargin < 7 || isempty(cp)
    cp = tachikomaController4LegParams();
end

conversion = legCommandToJointTorque3D(forceCmd.extensionForce, ...
    forceCmd.horizontalForce, forceCmd.lateralForce, forceCmd.wheelForce, ...
    jointPosition, euler, linkLength, wheelRadius);

widthTorque = -cp.hipRollKp * jointPosition(:, 1) - cp.hipRollKd * jointVelocity(:, 1);
widthTorque = min(max(widthTorque, -cp.hipRollTorqueMax), cp.hipRollTorqueMax);

cmd = struct();
cmd.hipRollTorqueCmd = conversion.hipRollTorque + widthTorque;
cmd.hipPitchTorqueCmd = conversion.hipPitchTorque;
cmd.kneeTorqueCmd = conversion.kneeTorque;
cmd.wheelTorqueCmd = conversion.wheelTorque;
cmd.hipRollWidthTorque = widthTorque;
cmd.forceTorque = conversion;
cmd.forceCmd = forceCmd;
end
