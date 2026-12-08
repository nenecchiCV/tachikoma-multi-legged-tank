function cmd = legCommandToJointTorque(P, T, Fw, jointPosition, linkLength, wheelRadius, legsPerGroup)
%LEGCOMMANDTOJOINTTORQUE Convert equivalent-leg force commands to joint torques.
%   P, T, and Fw rows are extension, horizontal, and wheel traction forces for
%   one independent leg or for a lumped pair. legsPerGroup divides those group
%   forces before applying the per-leg Jacobian transpose. Positive P pushes
%   the foot downward; positive T pushes it forward. hipPitch and knee torques
%   are actuator-coordinate torques for the thigh absolute angle and shin
%   absolute angle. Positive torque increases the corresponding positive-forward
%   angle. The transpose Jacobian is used directly, so no inverse Jacobian
%   amplifies commands near the fully extended singular posture.

if nargin < 5 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 6 || isempty(wheelRadius)
    wheelRadius = 0.03;
end
if nargin < 7 || isempty(legsPerGroup)
    legsPerGroup = 1;
end

P = P(:);
T = T(:);
Fw = Fw(:);
nLeg = size(jointPosition, 1);
if ~isequal(numel(P), nLeg, numel(T), nLeg, numel(Fw), nLeg)
    error('legCommandToJointTorque:sizeMismatch', ...
        'P, T, and Fw must have one row per jointPosition row.');
end

leg = jointToEquivalentLeg(jointPosition, [], linkLength);
hipTorque = zeros(nLeg, 1);
kneeTorque = zeros(nLeg, 1);
forcePerLeg = zeros(nLeg, 2);
for k = 1:nLeg
    force = [T(k); -P(k)] / legsPerGroup;
    tau = leg.jacobian(:, :, k).' * force;
    hipTorque(k) = tau(1);
    kneeTorque(k) = tau(2);
    forcePerLeg(k, :) = force.';
end

wheelTorque = (Fw / legsPerGroup) * wheelRadius;

cmd = struct();
cmd.hipPitchTorque = hipTorque;
cmd.kneeTorque = kneeTorque;
cmd.wheelTorque = wheelTorque;
cmd.jointTorque = [hipTorque, kneeTorque];
cmd.groupHipPitchTorque = legsPerGroup * hipTorque;
cmd.groupKneeTorque = legsPerGroup * kneeTorque;
cmd.groupWheelTorque = legsPerGroup * wheelTorque;
cmd.groupJointTorque = [cmd.groupHipPitchTorque, cmd.groupKneeTorque];
cmd.forcePerLeg = forcePerLeg;
cmd.singularityMeasure = leg.singularityMeasure;
cmd.nearSingular = leg.nearSingular;
cmd.linkLength = linkLength;
cmd.wheelRadius = wheelRadius;
cmd.legsPerGroup = legsPerGroup;
end
