function state = extract_3d_mode_case(result, targetMode, caseSeed)
%EXTRACT_3D_MODE_CASE Capture a production controller-mode transition.
%   The returned state contains plant truth, raw joint/wheel states, actuator
%   lag states approximated from output torque, and the exact packed
%   estimator/controller vectors at the first controller output in targetMode.

if nargin < 2 || isempty(targetMode)
    targetMode = 3;
end
if nargin < 3 || isempty(caseSeed)
    caseSeed = result.seed;
end
modeData = squeeze(result.ctrlOut.Data(:, 50));
idxCtrl = find(round(modeData) == targetMode, 1, 'first');
if isempty(idxCtrl)
    error('extract_3d_mode_case:noTargetMode', 'The result does not reach target mode %d.', targetMode);
end
t0 = result.ctrlOut.Time(idxCtrl);
[~, idxTruth] = min(abs(result.time(:) - t0));

z = result.truthBus;
pos = z.bodyPosition.Data(:, 1, idxTruth);
vel = z.bodyLinearVelocity.Data(:, 1, idxTruth);
quat = z.bodyOrientationQuat.Data(:, 1, idxTruth);
omegaBody = z.bodyAngularVelocity.Data(:, 1, idxTruth);
actTorque = z.actuatorTorque.Data(:, :, idxTruth);

raw = result.sensRaw;
jointPosition = zeros(4, 3);
jointVelocity = zeros(4, 3);
wheelRate = zeros(4, 1);
for leg = 1:4
    base = 22 + (leg - 1) * 40;
    roll = raw(base, idxTruth);
    hipPitch = raw(base + 1, idxTruth);
    kneeRel = raw(base + 2, idxTruth);
    rollRate = raw(base + 3, idxTruth);
    hipPitchRate = raw(base + 4, idxTruth);
    kneeRelRate = raw(base + 5, idxTruth);
    jointPosition(leg, :) = [roll, hipPitch, hipPitch + kneeRel];
    jointVelocity(leg, :) = [rollRate, hipPitchRate, hipPitchRate + kneeRelRate];
    wheelRate(leg) = raw(base + 6, idxTruth);
end

[~, idxEst] = min(abs(result.estState.Time(:) - t0));
state = struct();
state.seed = caseSeed;
state.name = sprintf('seed%d', caseSeed);
state.captureTime = t0;
state.x = pos(1);
state.y = pos(2);
state.z = pos(3);
state.vx = vel(1);
state.vy = vel(2);
state.vz = vel(3);
state.quaternion = quat(:);
state.euler = rotationMatrixToEuler3D(quatToRotationMatrix3D(quat));
state.bodyOmega = omegaBody(:);
state.jointPosition = jointPosition;
state.jointVelocity = jointVelocity;
state.wheelRate = wheelRate;
state.actuatorTorque = actTorque;
state.estVector = result.estState.Data(idxEst, :).';
state.ctrlVector = [result.ctrlOut.Data(idxCtrl, 1:12).'; ...
    result.ctrlOut.Data(idxCtrl, 54:59).'];
end
