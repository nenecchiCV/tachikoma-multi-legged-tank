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
[ctrl.planar, uPair, infoPlanar] = updateFrameController(ctrl.planar, estPlanar, dt, p, cp);

forceDist = distributePairCommand4Leg(uPair, est, cp);
forceCmd = struct();
forceCmd.extensionForce = forceDist.extensionForce;
forceCmd.horizontalForce = forceDist.horizontalForce;
forceCmd.lateralForce = forceDist.lateralForce;
forceCmd.wheelForce = forceDist.wheelForce;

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
info.estimatorPlanar = estPlanar;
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
estPlanar.lenRate = [mean(est.legLenRate(front)); mean(est.legLenRate(rear))];
estPlanar.meanLen = mean(est.legLen);
estPlanar.meanLenRate = mean(est.legLenRate);
estPlanar.relX = [mean(est.legForward(front)); mean(est.legForward(rear))];
estPlanar.relVX = [mean(est.legForwardRate(front)); mean(est.legForwardRate(rear))];
end
