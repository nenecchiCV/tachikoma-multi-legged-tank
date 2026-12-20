function cmd = legCommandToJointTorque(P, T, Fw, jointPosition, linkLength, wheelRadius, legsPerGroup, pitch, frame)
%LEGCOMMANDTOJOINTTORQUE Convert equivalent-leg force commands to joint torques.
%   P, T, and Fw rows are extension, horizontal, and wheel traction forces for
%   one independent leg or for a lumped pair. legsPerGroup divides those group
%   forces before applying the per-leg Jacobian transpose. Positive P pushes
%   the foot downward; positive T pushes it forward. hipPitch and knee torques
%   are actuator-coordinate torques for the thigh absolute angle and shin
%   absolute angle. Positive torque increases the corresponding positive-forward
%   angle. The transpose Jacobian is used directly, so no inverse Jacobian
%   amplifies commands near the fully extended singular posture.
%
%   FRAME selects the frame in which P and T are expressed: "body" (default)
%   applies [T; -P] directly in the hip-centered body frame, while "world"
%   interprets them as the world-frame vertical/horizontal foot forces used by
%   the reduced-order MIL and rotates them into the body frame by the body
%   pitch angle PITCH (scalar or one row per leg) before applying J.'.

if nargin < 5 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 6 || isempty(wheelRadius)
    wheelRadius = 0.03;
end
if nargin < 7 || isempty(legsPerGroup)
    legsPerGroup = 1;
end
if nargin < 8 || isempty(pitch)
    pitch = 0.0;
end
if nargin < 9 || isempty(frame)
    frame = "body";
end
worldFrame = lower(string(frame)) == "world";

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
    forceCmd = [T(k); -P(k)] / legsPerGroup;
    force = forceCmd;
    if worldFrame
        th = pitch(min(k, numel(pitch)));
        ct = cos(th);
        st = sin(th);
        force = [ct, st; -st, ct] * forceCmd;
    end
    tau = leg.jacobian(:, :, k).' * force;
    hipTorque(k) = tau(1);
    kneeTorque(k) = tau(2);
    forcePerLeg(k, :) = forceCmd.';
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
cmd.frame = string(frame);
cmd.pitch = pitch;
end
