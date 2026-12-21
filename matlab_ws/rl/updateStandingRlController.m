function [ctrl, torque16, info] = updateStandingRlController(ctrl, estOut, meas, dt)
%UPDATESTANDINGRLCONTROLLER One harness tick of the standing RL controller.
%   ESTOUT is the walking estimator output struct (position/velocity/euler).
%   MEAS is the estimator-interface measurement struct (imuGyro,
%   jointPosition, jointVelocity, wheelSpeed). The policy runs at the 50 Hz
%   control rate and its joint target is held between updates. The MIT
%   torque is re-evaluated from fresh encoder feedback every torqueDt
%   (200 Hz): Isaac Lab calls the explicit actuator model on every physics
%   step (sim.dt 5 ms), not once per control step. TORQUE16 is the held
%   actuator torque command vector ordered [hipRoll(4); hipPitch(4);
%   knee(4); wheel(4)] for the plant command bus.
%
%   ESTOP latches: once declared, the output stays at zero effort until the
%   controller is re-initialized (docs/specs/control/tachikoma-mode-interface.md:
%   clearing the trigger alone must not resume motion).

info = struct();
info.policyUpdated = false;
info.estop = ctrl.estopActive;
info.zeroEffort = ctrl.estopActive;
info.action = ctrl.lastAction;

% Wheel rolling angle integrates every harness tick so the weak position
% hold of the training environment is reproduced.
ctrl.wheelAngleInt = ctrl.wheelAngleInt + meas.wheelSpeed(:) * dt;

if ctrl.time + 1e-12 < ctrl.nextUpdateTime
    % Between policy updates: refresh the PD torque on the actuator grid.
    elapsed = ctrl.time - (ctrl.nextUpdateTime - ctrl.controlDt);
    if mod(round(elapsed / dt), max(1, round(ctrl.torqueDt / dt))) == 0
        ctrl.lastTorque16 = evaluateMitTorque(ctrl, meas);
    end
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
ctrl.estopActive = ctrl.estopActive || flags.estop;

torque16 = evaluateMitTorque(ctrl, meas);
ctrl.lastTorque16 = torque16;
ctrl.lastAction = action;
ctrl.nextUpdateTime = ctrl.nextUpdateTime + ctrl.controlDt;
ctrl.numUpdates = ctrl.numUpdates + 1;
ctrl.time = ctrl.time + dt;

info.policyUpdated = true;
info.estop = ctrl.estopActive;
info.zeroEffort = ctrl.estopActive;
info.action = action;
info.observation = obs;
info.targetJointPosition = reshape(safeCommand, 3, 4).';
end

function torque16 = evaluateMitTorque(ctrl, meas)
%EVALUATEMITTORQUE MIT-mode torque for the held joint target.
% Leg-major flat [FL_r FL_p FL_k FR_r ...] back to the 4x3 per-leg layout.
mit = struct();
mit.qDes = reshape(ctrl.prevCommandMatlab, 3, 4).';
mit.qdDes = zeros(4, 3);
mit.kp = repmat(ctrl.legStiffness, 4, 3);
mit.kd = repmat(ctrl.legDamping, 4, 3);
mit.tauFF = zeros(4, 3);
mit.wheelSpeedCmd = zeros(4, 1);
mit.wheelSpeedKp = repmat(ctrl.wheelDamping, 4, 1);
mit.wheelTorqueFF = ctrl.wheelPositionStiffness * (0.0 - ctrl.wheelAngleInt);
if ctrl.estopActive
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
end
