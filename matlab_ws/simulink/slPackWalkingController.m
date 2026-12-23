function v = slPackWalkingController(ctrl)
%SLPACKWALKINGCONTROLLER Pack the walking integration controller state.
%   Fixed-width packing (229 elements) for the harness feedback loop. Only
%   true dynamic state is packed; constant filter and tuning parameters are
%   reconstructed from the walking scenario vector by
%   slUnpackWalkingController. The attitude integral state of the force
%   layer rides at the tail. Variable-length event logs are evaluation
%   material, not feedback state, and are dropped here — matching the
%   packing convention of slPackWalkingEstimator.

v = zeros(232, 1);

% supervisor (1-6)
v(1) = ctrl.supervisor.mode;
v(2) = ctrl.supervisor.targetMode;
v(3) = ctrl.supervisor.previousMode;
v(4) = ctrl.supervisor.tState;
v(5) = double(ctrl.supervisor.jumpRequestLatch);
v(6) = double(ctrl.supervisor.recoveryComplete);

% scheduler (7-35)
s = ctrl.planner.scheduler;
v(7) = s.time;
v(8) = s.cyclePhase;
v(9) = double(s.blendActive);
v(10) = s.blendTime;
v(11) = s.blendDuration;
v(12:15) = s.swingStartCount;
v(16:19) = s.swingEndCount;
% Never-swung timestamps are -inf in the scheduler state; Simulink signals
% must stay finite, so they pack as a large negative sentinel.
v(20:23) = max(s.lastSwingStartTime, -1e9);
v(24:27) = max(s.lastSwingEndTime, -1e9);
v(28:31) = double(s.inSwing);
v(32:35) = s.legPhase;

% planner time/yaw (36-37)
v(36) = ctrl.planner.time;
v(37) = ctrl.planner.yaw;

% contacts (38-81)
v(38:49) = reshape(ctrl.planner.contactsWorld, [], 1);
v(50:61) = reshape(ctrl.planner.footholdTargets, [], 1);
v(62:65) = double(ctrl.planner.swingActive);
v(66:77) = reshape(ctrl.planner.swingLiftoff, [], 1);
% swingTargetIndex is a legacy unused planner field; its slots carry the
% monotonic march reference (79:80) instead. v(78) and v(81) are reserved.
v(79:80) = ctrl.planner.marchXY;

% body reference (82-91)
v(82:83) = ctrl.planner.bodyRefXY;
v(84) = ctrl.planner.bodyRefZ;
v(85:86) = ctrl.planner.bodyRefVelXY;
v(87:88) = ctrl.planner.stabilityTargetWorld;
% The support margin is +inf before the first polygon evaluation; pack it
% clamped to a physically meaningless-but-finite range.
v(89) = min(max(ctrl.planner.supportMargin, -1.0), 1.0);
v(90) = ctrl.planner.activeConstraintLeg;
v(91) = ctrl.planner.stepCount;

% force controller (92-131)
activeSet = false(32, 1);
n = min(numel(ctrl.forceCtrl.activeSet), 32);
if n > 0
    activeSet(1:n) = ctrl.forceCtrl.activeSet(1:n);
end
v(92:123) = double(activeSet);
v(124:127) = ctrl.forceCtrl.probeDepth;
v(128:131) = double(ctrl.forceCtrl.swingContactLatch);

% wheel lock (132-144)
v(132:135) = ctrl.wheelTheta;
v(136:139) = ctrl.wheelThetaRef;
v(140:143) = ctrl.wheelLockIntegral;
v(144) = double(ctrl.wheelLockEngaged);

% held MIT command (145-204)
v(145:156) = reshape(ctrl.mitHeld.qDes, [], 1);
v(157:168) = reshape(ctrl.mitHeld.qdDes, [], 1);
v(169:180) = reshape(ctrl.mitHeld.kp, [], 1);
v(181:192) = reshape(ctrl.mitHeld.kd, [], 1);
v(193:204) = reshape(ctrl.mitHeld.tauFF, [], 1);

% gait info cache (205-220)
v(205:208) = double(ctrl.gaitInfoCache.scheduledContact);
v(209:212) = ctrl.gaitInfoCache.swingProgress;
v(213:216) = ctrl.gaitInfoCache.timeToSwingEnd;
v(217:220) = ctrl.gaitInfoCache.timeToSwingStart;

% misc (221-229)
v(221) = ctrl.time;
v(222) = ctrl.tick;
v(223) = double(ctrl.estopActive);
v(224:226) = ctrl.poseReference;
v(227) = ctrl.qpExitflag;
v(228) = ctrl.earlyContactCount;
v(229) = ctrl.lateContactCount;
if isfield(ctrl.forceCtrl, 'attitudeIntError')
    v(230:232) = ctrl.forceCtrl.attitudeIntError;
end
end
