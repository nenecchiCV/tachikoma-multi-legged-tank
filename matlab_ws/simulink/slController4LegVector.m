function out = slController4LegVector(in)
%SLCONTROLLER4LEGVECTOR Vector-input wrapper for the 4-leg controller.
%   Input is [controllerState(18); estimator3D(105); previousTorque(16); time]
%   optionally followed by the scenario controller vector (101 elements in
%   legacy inputs, 117 elements in the current layout).
%   Output keeps the legacy first 52 channels as [planarControllerState(11);
%   torqueCommand(16); pairCommand(6); perLegForce(16); mode; zRef; vDes],
%   then appends supervisoryState(6) and supervisoryMode.

ctrlVec = in(1:18);
estVec = in(19:123);
torquePrev = in(124:139);
t = in(140);
scenarioVec = zeros(117, 1);
if numel(in) > 140
    scenarioVec = in(141:end);
end
dt = 0.0005;
controlDecimation = 2;

p = tachikomaFrameParams();
cp = tachikomaController4LegParams('multibody');
cp = applyScenarioControllerVector(cp, scenarioVec);
ctrl = slUnpackFrameController4Leg(ctrlVec);
est = slUnpackFrameEstimator3D(estVec);

doUpdate = mod(round(t / dt), controlDecimation) == 0;
if doUpdate
    [ctrlNext, cmd, info] = updateFrameController4Leg(ctrl, est, controlDecimation * dt, p, cp);
    torque = [cmd.hipRollTorqueCmd; cmd.hipPitchTorqueCmd; cmd.kneeTorqueCmd; cmd.wheelTorqueCmd];
    pairCommand = cmd.pairCommand;
    perLegForce = [cmd.extensionForce; cmd.horizontalForce; cmd.lateralForce; cmd.wheelForce];
    supervisoryMode = info.supervisor.mode;
else
    ctrlNext = ctrl;
    torque = torquePrev;
    pairCommand = zeros(6, 1);
    perLegForce = zeros(16, 1);
    info = struct('mode', ctrl.mode, 'zRef', ctrl.planar.zRef, 'vDes', ctrl.planar.vDes);
    supervisoryMode = ctrl.supervisor.mode;
end

out = zeros(60, 1);
out(1:12) = slPackFrameController(ctrlNext.planar);
out(13:28) = torque;
out(29:34) = pairCommand;
out(35:50) = perLegForce;
out(51) = info.mode;
out(52) = info.zRef;
out(53) = info.vDes;
out(54) = ctrlNext.supervisor.mode;
out(55) = ctrlNext.supervisor.targetMode;
out(56) = ctrlNext.supervisor.previousMode;
out(57) = ctrlNext.supervisor.tState;
out(58) = double(ctrlNext.supervisor.jumpRequestLatch);
out(59) = double(ctrlNext.supervisor.recoveryComplete);
out(60) = supervisoryMode;
end
