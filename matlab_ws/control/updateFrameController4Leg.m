function [ctrl, cmd, info] = updateFrameController4Leg(ctrl, est, dt, p, cp)
%UPDATEFRAMECONTROLLER4LEG Four-leg independent controller.
%   The step-jump mode logic and longitudinal pair-level force generation are
%   inherited from the validated planar controller. This function aggregates
%   four physical contacts into front/rear effective pairs for that logic,
%   then redistributes the pair commands to independent legs and adds roll,
%   lateral-stance, and yaw retention. No plant truth enters this function.

if nargin < 5 || isempty(cp)
    cp = tachikomaController4LegParams('multibody');
end

estPlanar = estimator3DToPlanarState(est);
[ctrl.planar, uPairPlanar, infoPlanar] = updateFrameController(ctrl.planar, estPlanar, dt, p, cp);
cpArm = cp;
if ctrl.planar.mode == cp.modeBoost
    cpArm.useRealArmPitchDistribution = false;
end
[uPair, armDistribution] = adjustVerticalPairArms4Leg(uPairPlanar, est, p, cpArm);

flightLenTarget = [];
horizontalPlan = [];
if ctrl.planar.mode == cp.modeFlight
    flightLenTarget = struct('target', infoPlanar.rDes, 'rate', infoPlanar.rRateDes);
    horizontalPlan = struct('target', infoPlanar.relXDes, ...
        'rate', infoPlanar.relXRateDes, ...
        'kp', infoPlanar.swingKp, 'kd', infoPlanar.swingKd);
elseif ctrl.planar.mode == cp.modeLand && isfinite(cp.landAirExtendLen)
    landLen = nan(2, 1);
    landRate = zeros(2, 1);
    for pair = 1:2
        if ~est.pairContact(pair)
            landLen(pair) = cp.landAirExtendLen;
        end
    end
    if any(isfinite(landLen))
        flightLenTarget = struct('target', landLen, 'rate', landRate);
    end
end
forceDist = distributePairCommand4Leg(uPair, est, cp, flightLenTarget, horizontalPlan, ctrl.planar.mode);
forceCmd = struct();
forceCmd.extensionForce = forceDist.extensionForce;
forceCmd.horizontalForce = forceDist.horizontalForce;
forceCmd.lateralForce = forceDist.lateralForce;
forceCmd.wheelForce = forceDist.wheelForce;
if isfield(forceDist, 'hipRollAngleRef')
    forceCmd.hipRollAngleRef = forceDist.hipRollAngleRef;
end

euler = [est.roll; est.pitch; est.yaw];
cmdBus = fourLegForceCommandToJointBus(forceCmd, est.jointPosition, ...
    est.jointVelocity, euler, p.skeleton.geometry.thighLength, ...
    p.skeleton.geometry.wheelRadius, cp);

cmd = struct();
cmd.pairCommand = uPair;
cmd.extensionForce = forceCmd.extensionForce;
cmd.horizontalForce = forceCmd.horizontalForce;
cmd.lateralForce = forceCmd.lateralForce;
cmd.wheelForce = forceCmd.wheelForce;
cmd.hipRollTorqueCmd = cmdBus.hipRollTorqueCmd;
cmd.hipPitchTorqueCmd = cmdBus.hipPitchTorqueCmd;
cmd.kneeTorqueCmd = cmdBus.kneeTorqueCmd;
cmd.wheelTorqueCmd = cmdBus.wheelTorqueCmd;
cmd.forceTorque = cmdBus.forceTorque;
cmd.hipRollWidthTorque = cmdBus.hipRollWidthTorque;

ctrl.mode = ctrl.planar.mode;
ctrl.tMode = ctrl.planar.tMode;
ctrl.faultReason = ctrl.planar.faultReason;

info = infoPlanar;
info.distribution = forceDist;
info.armDistribution = armDistribution;
info.pairCommandPlanar = uPairPlanar;
info.estimatorPlanar = estPlanar;
end

function [uAdj, armInfo] = adjustVerticalPairArms4Leg(u, est, p, cp)
uAdj = u;
armInfo = struct('applied', false, 'frontArm', NaN, 'rearArm', NaN, ...
    'momentDesired', NaN, 'frontForceBefore', u(1), 'rearForceBefore', u(2));
if ~isfield(cp, 'useRealArmPitchDistribution') || ~cp.useRealArmPitchDistribution
    return;
end
if ~all(est.pairContact)
    return;
end
forceTotal = u(1) + u(2);
if forceTotal <= 1e-6
    return;
end
skeleton = p.skeleton;
leg = jointToLeg3D(est.jointPosition, zeros(size(est.jointPosition)), ...
    skeleton.geometry.thighLength);
legRel = leg.position + skeleton.geometry.hipPositions;
R = eulerToRotationMatrix3D([est.roll; est.pitch; est.yaw]);
footRelWorld = (R * legRel.').';
frontArm = mean(footRelWorld(1:2, 1));
rearArm = mean(footRelWorld(3:4, 1));
armSpan = frontArm - rearArm;
if armSpan < 0.05
    return;
end
momentDesired = (u(1) - 0.5 * forceTotal) * 2 * p.hipX;
frontForce = (momentDesired - rearArm * forceTotal) / armSpan;
frontForce = min(max(frontForce, 0.0), forceTotal);
rearForce = forceTotal - frontForce;
uAdj(1) = frontForce;
uAdj(2) = rearForce;
armInfo.applied = true;
armInfo.frontArm = frontArm;
armInfo.rearArm = rearArm;
armInfo.momentDesired = momentDesired;
armInfo.frontForceAfter = frontForce;
armInfo.rearForceAfter = rearForce;
end


function estPlanar = estimator3DToPlanarState(est)
% Aggregate the physical four-leg estimator output into the planar effective
% front/rear pair vocabulary without altering units or signal meaning.
front = [1, 2];
rear = [3, 4];

estPlanar = struct();
estPlanar.calibrated = est.calibrated;
estPlanar.stepKnown = est.stepKnown;
estPlanar.stepDist = est.stepDist;
estPlanar.stepHeight = est.stepHeight;
estPlanar.vx = est.vx;
estPlanar.vz = est.vz;
estPlanar.z = est.z;
estPlanar.theta = est.pitch;
estPlanar.omega = est.pitchRate;
estPlanar.airTime = est.airTime;
estPlanar.anyContact = est.anyContact;
estPlanar.contact = [any(est.contact(front)); any(est.contact(rear))];
estPlanar.bothContacts = all(estPlanar.contact);
estPlanar.len = [mean(est.legLen(front)); mean(est.legLen(rear))];
estPlanar.legLenPairMin = [min(est.legLen(front)); min(est.legLen(rear))];
estPlanar.lenRate = [mean(est.legLenRate(front)); mean(est.legLenRate(rear))];
estPlanar.meanLen = mean(est.legLen);
estPlanar.meanLenRate = mean(est.legLenRate);
estPlanar.relX = [mean(est.legForward(front)); mean(est.legForward(rear))];
estPlanar.relVX = [mean(est.legForwardRate(front)); mean(est.legForwardRate(rear))];
end
