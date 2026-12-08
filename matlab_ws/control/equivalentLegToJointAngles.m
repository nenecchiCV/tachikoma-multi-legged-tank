function inv = equivalentLegToJointAngles(legLength, legAngle, linkLength, elbowSign)
%EQUIVALENTLEGTOJOINTANGLES Inverse kinematics of the equal-link planar leg.
%   legAngle is positive forward from the downward vertical. elbowSign=+1
%   selects hipPitch=legAngle+alpha and kneeAbsolute=legAngle-alpha, the
%   forward-knee assembly used by the skeleton source of truth. Lengths outside
%   the equal-link workspace are clipped to the nearest reachable length.

if nargin < 3 || isempty(linkLength)
    linkLength = 0.20;
end
if nargin < 4 || isempty(elbowSign)
    elbowSign = 1.0;
end

ratioRaw = legLength(:) / (2 * linkLength);
ratio = min(max(ratioRaw, 0.0), 1.0);
alpha = acos(ratio);
phi = legAngle(:);

hipPitch = phi + elbowSign * alpha;
kneeAbsolute = phi - elbowSign * alpha;

inv = struct();
inv.hipPitch = hipPitch;
inv.kneeAbsolute = kneeAbsolute;
inv.jointPosition = [hipPitch, kneeAbsolute];
inv.alpha = alpha;
inv.requestedLength = legLength(:);
inv.effectiveLength = 2 * linkLength * ratio;
inv.clipped = ratio ~= ratioRaw;
inv.clipRatio = ratio;
inv.elbowSign = elbowSign;
end
