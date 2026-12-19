function torques = tachikoma3DStaticTorqueCommand(skeleton)
%TACHIKOMA3DSTATICTORQUECOMMAND Nominal four-leg static support torques.
%   The returned arrays are indexed by leg in the public logical joint
%   coordinates [hipRoll, hipPitch, kneeAbsolute]. These are feedforward
%   actuator torque commands before QDD saturation, lag, and friction.

if nargin < 1 || isempty(skeleton)
    skeleton = tachikomaSkeletonParams();
end
q = nominalJointPositions3D(skeleton);
pLeg = 0.25 * skeleton.massFrame * 9.80665;
cmd = legCommandToJointTorque3D(repmat(pLeg, 4, 1), zeros(4, 1), zeros(4, 1), ...
    zeros(4, 1), q, zeros(3, 1), skeleton.geometry.thighLength, skeleton.geometry.wheelRadius);
tauGrav = legGravityTorque3D(q, skeleton.legMasses, skeleton.geometry.thighLength, 9.80665);
torques = struct();
torques.hipRoll = tauGrav(:, 1);
torques.hipPitch = cmd.hipPitchTorque + tauGrav(:, 2);
torques.knee = cmd.kneeTorque + tauGrav(:, 3);
torques.wheel = zeros(4, 1);
torques.legForce = repmat(pLeg, 4, 1);
torques.jointPosition = q;
end
