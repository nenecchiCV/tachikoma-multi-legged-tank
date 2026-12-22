function ctrl = slUnpackWalkingController(v, scenarioVector)
%SLUNPACKWALKINGCONTROLLER Inverse of slPackWalkingController.
%   Constant tuning parameters (gait, gains, limits) are reconstructed from
%   the packed walking scenario vector — the same constant the harness feeds
%   the controller wrapper — and the packed dynamic state overwrites the
%   initial values. This keeps parsim workers independent of base workspace
%   state while still allowing per-scenario tuning overrides.

arguments
    v (232, 1) double
    scenarioVector (48, 1) double = tachikomaWalkingScenarioVector(struct())
end

ctrl = initWalkingControllerState(scenarioVector);

% supervisor
ctrl.supervisor.mode = v(1);
ctrl.supervisor.targetMode = v(2);
ctrl.supervisor.previousMode = v(3);
ctrl.supervisor.tState = v(4);
ctrl.supervisor.jumpRequestLatch = logical(v(5));
ctrl.supervisor.recoveryComplete = logical(v(6));

% scheduler
ctrl.planner.scheduler.time = v(7);
ctrl.planner.scheduler.cyclePhase = v(8);
ctrl.planner.scheduler.blendActive = logical(v(9));
ctrl.planner.scheduler.blendTime = v(10);
ctrl.planner.scheduler.blendDuration = v(11);
ctrl.planner.scheduler.swingStartCount = v(12:15);
ctrl.planner.scheduler.swingEndCount = v(16:19);
ctrl.planner.scheduler.lastSwingStartTime = v(20:23);
ctrl.planner.scheduler.lastSwingEndTime = v(24:27);
ctrl.planner.scheduler.inSwing = logical(v(28:31));
ctrl.planner.scheduler.legPhase = v(32:35);

% planner
ctrl.planner.time = v(36);
ctrl.planner.yaw = v(37);
ctrl.planner.contactsWorld = reshape(v(38:49), 4, 3);
ctrl.planner.footholdTargets = reshape(v(50:61), 4, 3);
ctrl.planner.swingActive = logical(v(62:65));
ctrl.planner.swingLiftoff = reshape(v(66:77), 4, 3);
ctrl.planner.swingTargetIndex = v(78:81);
ctrl.planner.bodyRefXY = v(82:83);
ctrl.planner.bodyRefZ = v(84);
ctrl.planner.bodyRefVelXY = v(85:86);
ctrl.planner.stabilityTargetWorld = v(87:88);
ctrl.planner.supportMargin = v(89);
ctrl.planner.activeConstraintLeg = v(90);
ctrl.planner.stepCount = v(91);

% force controller
ctrl.forceCtrl.activeSet = logical(v(92:123));
ctrl.forceCtrl.probeDepth = v(124:127);
ctrl.forceCtrl.swingContactLatch = logical(v(128:131));

% wheel lock
ctrl.wheelTheta = v(132:135);
ctrl.wheelThetaRef = v(136:139);
ctrl.wheelLockIntegral = v(140:143);
ctrl.wheelLockEngaged = logical(v(144));

% held MIT command
ctrl.mitHeld.qDes = reshape(v(145:156), 4, 3);
ctrl.mitHeld.qdDes = reshape(v(157:168), 4, 3);
ctrl.mitHeld.kp = reshape(v(169:180), 4, 3);
ctrl.mitHeld.kd = reshape(v(181:192), 4, 3);
ctrl.mitHeld.tauFF = reshape(v(193:204), 4, 3);

% gait info cache
ctrl.gaitInfoCache = struct('scheduledContact', logical(v(205:208)), ...
    'swingProgress', v(209:212), 'timeToSwingEnd', v(213:216), ...
    'timeToSwingStart', v(217:220));

% misc
ctrl.time = v(221);
ctrl.tick = v(222);
ctrl.estopActive = logical(v(223));
ctrl.poseReference = v(224:226);
ctrl.qpExitflag = v(227);
ctrl.earlyContactCount = v(228);
ctrl.lateContactCount = v(229);
ctrl.forceCtrl.attitudeIntError = v(230:232);
end
