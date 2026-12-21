function [ctrl, torque16, info] = updateStandingRlController(ctrl, estOut, meas, dt)
%UPDATESTANDINGRLCONTROLLER One harness tick of the standing RL controller.
%   ESTOUT is the walking estimator output struct (position/velocity/euler).
%   MEAS is the estimator-interface measurement struct (imuGyro,
%   jointPosition, jointVelocity, wheelSpeed). The policy inference and MIT
%   torque evaluation run at the 50 Hz control rate; TORQUE16 is the held
%   actuator torque command vector ordered [hipRoll(4); hipPitch(4);
%   knee(4); wheel(4)] for the plant command bus. Between control updates
%   the previous torque is held exactly, matching the Isaac actuator, which
%   evaluates the MIT torque once per control step and integrates the QDD
%   recurrence over the actuator microsteps with that fixed command.

info = struct();
info.policyUpdated = false;
info.estop = ctrl.estopActive;
info.zeroEffort = false;
info.action = ctrl.lastAction;

% Wheel rolling angle integrates every harness tick so the weak position
% hold of the training environment is reproduced.
ctrl.wheelAngleInt = ctrl.wheelAngleInt + meas.wheelSpeed(:) * dt;

if ctrl.time + 1e-12 < ctrl.nextUpdateTime
    torque16 = ctrl.lastTorque16;
    ctrl.time = ctrl.time + dt;
    return;
end

% --- 50 Hz control update ---------------------------------------------------
estObs = estOut;
estObs.gyroBody = meas.imuGyro(:);
obs = buildStandingObservation(estObs, meas.jointPosition, meas.jointVelocity, ...
    ctrl.lastAction, ctrl.defaultJointPosition);
action = inferStandingPolicyMLP(ctrl.policy, obs);

targetIsaac = ctrl.defaultIsaacLogical + ctrl.actionScale * action;
targetMatlab = jointOrderingIsaacLab('isaacToMatlab') * targetIsaac;

state = struct('euler', estOut.euler(:), 'jointPosition', meas.jointPosition);
[safeCommand, flags] = applyWalkingSafetyLayer(targetMatlab, state, ...
    'previousCommand', ctrl.prevCommandMatlab, 'dt', ctrl.controlDt);
ctrl.prevCommandMatlab = safeCommand;
ctrl.estopActive = flags.estop;

% Leg-major flat [FL_r FL_p FL_k FR_r ...] back to the 4x3 per-leg layout.
qDes = reshape(safeCommand, 3, 4).';

mit = struct();
mit.qDes = qDes;
mit.qdDes = zeros(4, 3);
mit.kp = repmat(ctrl.legStiffness, 4, 3);
mit.kd = repmat(ctrl.legDamping, 4, 3);
mit.tauFF = zeros(4, 3);
mit.wheelSpeedCmd = zeros(4, 1);
mit.wheelSpeedKp = repmat(ctrl.wheelDamping, 4, 1);
mit.wheelTorqueFF = ctrl.wheelPositionStiffness * (0.0 - ctrl.wheelAngleInt);
if flags.zeroEffort
    mit.kp(:) = 0.0;
    mit.kd(:) = 0.0;
    mit.tauFF(:) = 0.0;
    mit.wheelSpeedKp(:) = 0.0;
    mit.wheelTorqueFF(:) = 0.0;
end

torqueCmd = tachikomaMitBusToTorqueCommand(mit, meas.jointPosition, ...
    meas.jointVelocity, meas.wheelSpeed(:));
torque16 = [torqueCmd.hipRollTorqueCmd(:); torqueCmd.hipPitchTorqueCmd(:); ...
    torqueCmd.kneeTorqueCmd(:); torqueCmd.wheelTorqueCmd(:)];

ctrl.lastTorque16 = torque16;
ctrl.lastAction = action;
ctrl.nextUpdateTime = ctrl.nextUpdateTime + ctrl.controlDt;
ctrl.numUpdates = ctrl.numUpdates + 1;
ctrl.time = ctrl.time + dt;

info.policyUpdated = true;
info.estop = flags.estop;
info.zeroEffort = flags.zeroEffort;
info.action = action;
info.observation = obs;
info.targetJointPosition = qDes;
end
