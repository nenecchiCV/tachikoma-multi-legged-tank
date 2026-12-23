function out = slWalkingControllerVector(in)
%SLWALKINGCONTROLLERVECTOR Vector-input wrapper of the walking controller.
%   in = [ctrlVec(232); estVec(486); measVec(46); walkingScenarioVec(48)].
%   out = [ctrlVecNext(232); torque(16); gaitInfo(16); log(48)]. The torque
%   layout is [hipRoll(4); hipPitch(4); knee(4); wheel(4)], matching the
%   harness bus-creator split. gaitInfo feeds the walking estimator through
%   a unit delay. Constants are reconstructed from the scenario vector in
%   slUnpackWalkingController, so the block needs no base workspace state.
%   Runs at the 1 kHz torque-loop rate of the mode interface specification.

ctrlVec = in(1:232);
estVec = in(233:718);
measVec = in(719:764);
scenarioVec = in(765:end);

ctrl = slUnpackWalkingController(ctrlVec, scenarioVec);

est = struct();
est.position = estVec(1:3);
est.velocity = estVec(4:6);
est.euler = estVec(7:9);
est.footWorld = reshape(estVec(16:27), 4, 3);
est.contactProbability = estVec(478:481);
est.contactBinary = logical(estVec(482:485));

meas = slUnpackFrameMeasurement3D(measVec);

[ctrlNext, torqueCmd, logOut] = updateWalkingController(ctrl, est, meas, 0.001);

out = zeros(312, 1);
out(1:232) = slPackWalkingController(ctrlNext);
out(233:236) = torqueCmd.hipRollTorqueCmd;
out(237:240) = torqueCmd.hipPitchTorqueCmd;
out(241:244) = torqueCmd.kneeTorqueCmd;
out(245:248) = torqueCmd.wheelTorqueCmd;
out(249:252) = double(logOut.gaitInfo.scheduledContact);
out(253:256) = logOut.gaitInfo.swingProgress;
out(257:260) = logOut.gaitInfo.timeToSwingEnd;
out(261:264) = logOut.gaitInfo.timeToSwingStart;

% logging section (265:312, 48 wide)
out(265) = logOut.mode;
out(266) = double(logOut.estopActive);
out(267) = logOut.supportMargin;
out(268:270) = logOut.poseReference;
out(271:273) = logOut.bodyVelocityCommand;
out(274) = double(logOut.walkingActive);
out(275) = double(logOut.wheelLockEngaged);
out(276) = logOut.qpExitflag;
out(277) = logOut.wrenchErrorNorm;
out(278) = logOut.earlyContactCount;
out(279) = logOut.lateContactCount;
out(280:283) = double(logOut.swingStartEvents);
out(284:287) = double(logOut.swingEndEvents);
out(288:299) = reshape(logOut.forcesYaw, [], 1);
out(300) = logOut.plannerYaw;
out(301:302) = logOut.bodyRefXY;
out(303) = logOut.bodyRefZ;
out(304:307) = double(logOut.swingActive);
out(308:311) = logOut.wheelTorque;
out(312) = logOut.time;
end
