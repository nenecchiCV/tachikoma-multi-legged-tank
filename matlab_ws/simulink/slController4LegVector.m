function out = slController4LegVector(in)
%SLCONTROLLER4LEGVECTOR Vector-input wrapper for the 4-leg controller.
%   Input is [controllerState(11); estimator3D(99); previousTorque(16); time]
%   optionally followed by the 69-element scenario controller vector.
%   Output is [controllerState(11); torqueCommand(16); pairCommand(6);
%   perLegForce(16); mode; zRef; vDes].

ctrlVec = in(1:11);
estVec = in(12:110);
torquePrev = in(111:126);
t = in(127);
scenarioVec = zeros(69, 1);
if numel(in) >= 196
    scenarioVec = in(128:196);
end
dt = 0.0005;
controlDecimation = 2;

p = tachikomaFrameParams();
cp = tachikomaController4LegParams('multibody');
cp = applyScenarioControllerVector(cp, scenarioVec);
ctrl = struct();
ctrl.planar = slUnpackFrameController(ctrlVec);
ctrl.mode = ctrl.planar.mode;
ctrl.tMode = ctrl.planar.tMode;
ctrl.faultReason = ctrl.planar.faultReason;
est = slUnpackFrameEstimator3D(estVec);

doUpdate = mod(round(t / dt), controlDecimation) == 0;
if doUpdate
    [ctrlNext, cmd, info] = updateFrameController4Leg(ctrl, est, controlDecimation * dt, p, cp);
    torque = [cmd.hipRollTorqueCmd; cmd.hipPitchTorqueCmd; cmd.kneeTorqueCmd; cmd.wheelTorqueCmd];
    pairCommand = cmd.pairCommand;
    perLegForce = [cmd.extensionForce; cmd.horizontalForce; cmd.lateralForce; cmd.wheelForce];
else
    ctrlNext = ctrl;
    torque = torquePrev;
    pairCommand = zeros(6, 1);
    perLegForce = zeros(16, 1);
    info = struct('mode', ctrl.mode, 'zRef', ctrl.planar.zRef, 'vDes', ctrl.planar.vDes);
end

out = zeros(52, 1);
out(1:11) = slPackFrameController(ctrlNext.planar);
out(12:27) = torque;
out(28:33) = pairCommand;
out(34:49) = perLegForce;
out(50) = info.mode;
out(51) = info.zRef;
out(52) = info.vDes;
end
