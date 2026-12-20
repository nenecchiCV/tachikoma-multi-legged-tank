function result = run_tachikoma_3d_open_loop(modelName, caseName, tEnd)
%RUN_TACHIKOMA_3D_OPEN_LOOP Open-loop scenarios for the independent 4-leg 3-D plant.
%   Cases:
%     static              - nominal static support torque, level body
%     symmetricExtension  - simultaneous four-leg maximum extension
%     sideExtension       - left pair extends, right pair holds static torque
%     obliqueDrop         - rolled initial attitude drop with weak support
%     freefall            - zero-torque drop from 1 m for cross-simulator audit
%   Returns raw sensor data, truth struct, time, and case metrics.

if nargin < 2 || isempty(caseName)
    caseName = 'static';
end
skeleton = tachikomaSkeletonParams();
q0 = nominalJointPositions3D(skeleton);
g = skeleton.geometry;
switch caseName
    case 'static'
        if nargin < 3, tEnd = 0.5; end
    case 'symmetricExtension'
        if nargin < 3, tEnd = 0.7; end
    case 'sideExtension'
        if nargin < 3, tEnd = 0.7; end
    case 'obliqueDrop'
        if nargin < 3, tEnd = 0.7; end
    case 'freefall'
        if nargin < 3, tEnd = 0.3; end
    otherwise
        error('run_tachikoma_3d_open_loop:case', 'Unknown case %s.', caseName);
end

inputData = tachikoma3DStaticInput(modelName, tEnd);
bodyJoint = [modelName '/Body 6DOF Joint'];
if strcmp(caseName, 'symmetricExtension')
    [hip, knee] = extensionTorqueProfile(750, 4, q0, skeleton, tEnd);
    inputData{1}.hipPitchTorqueCmd = hip;
    inputData{1}.kneeTorqueCmd = knee;
elseif strcmp(caseName, 'sideExtension')
    [hipHigh, kneeHigh] = extensionTorqueProfile(750, 4, q0, skeleton, tEnd);
    hipData = repmat(inputData{1}.hipPitchTorqueCmd.Data(:, :, 1), 1, 1, numel(hipHigh.Time));
    kneeData = repmat(inputData{1}.kneeTorqueCmd.Data(:, :, 1), 1, 1, numel(kneeHigh.Time));
    leftLegs = [1, 3];
    hipData(leftLegs, :, :) = hipHigh.Data(leftLegs, :, :);
    kneeData(leftLegs, :, :) = kneeHigh.Data(leftLegs, :, :);
    inputData{1}.hipPitchTorqueCmd = timeseries(hipData, hipHigh.Time);
    inputData{1}.kneeTorqueCmd = timeseries(kneeData, hipHigh.Time);
elseif strcmp(caseName, 'obliqueDrop')
    % Roll the chassis about the forward axis so one side contacts first.
    rollRad = deg2rad(9);
    lift = 0.02;
    applyInitialBodyRoll(bodyJoint, rollRad, g.legRadialNominal + g.wheelRadius + lift);
elseif strcmp(caseName, 'freefall')
    inputNames = {'hipRollTorqueCmd', 'hipPitchTorqueCmd', 'kneeTorqueCmd', 'wheelTorqueCmd'};
    for k = 1:numel(inputNames)
        zeroTs = inputData{1}.(inputNames{k});
        zeroTs.Data(:) = 0.0;
        inputData{1}.(inputNames{k}) = zeroTs;
    end
    set_param(bodyJoint, 'PyPositionTargetValue', '1.0');
end

simIn = Simulink.SimulationInput(modelName);
simIn = simIn.setExternalInput(inputData);
set_param(modelName, 'StopTime', num2str(tEnd, 15));
simOut = sim(simIn);
if strcmp(caseName, 'obliqueDrop') || strcmp(caseName, 'freefall')
    restoreInitialLevelBody(bodyJoint, skeleton);
end

sens = simOut.yout.get(1).Values;
raw = squeeze(sens.Data);
truth = simOut.yout.get(2).Values;
time = sens.Time;
result = struct('caseName', caseName, 'time', time, 'raw', raw, 'truth', truth, ...
    'inputData', inputData);
result.metrics = evaluateOpenLoopMetrics(result, skeleton);
end

function [hipTs, kneeTs] = extensionTorqueProfile(pLeg, nLeg, q0, skeleton, tEnd)
%EXTENSIONTORQUEPROFILE Constant maximum-extension force converted to torques.
ts = [0, 0.05, tEnd].';
hip = zeros(numel(ts), nLeg);
knee = zeros(numel(ts), nLeg);
cmd = legCommandToJointTorque3D(repmat(pLeg, nLeg, 1), zeros(nLeg, 1), zeros(nLeg, 1), ...
    zeros(nLeg, 1), q0, zeros(3, 1), skeleton.geometry.thighLength, skeleton.geometry.wheelRadius);
hip(:, :) = repmat(cmd.hipPitchTorque.', numel(ts), 1);
knee(:, :) = repmat(cmd.kneeTorque.', numel(ts), 1);
hipTs = timeseries(permute(hip.', [1, 3, 2]), ts);
kneeTs = timeseries(permute(knee.', [1, 3, 2]), ts);
end

function applyInitialBodyRoll(bodyJoint, rollRad, height)
%APPLYINITIALBODYROLL Pose the 6-DOF joint with a roll about the forward axis.
set_param(bodyJoint, 'PyPositionTargetValue', num2str(height, 15));
set_param(bodyJoint, 'SphPositionTargetRotationMethod', 'StandardAxis');
set_param(bodyJoint, 'SphPositionTargetRotationStandardAxis', '+X');
set_param(bodyJoint, 'SphPositionTargetRotationAngle', num2str(rad2deg(rollRad), 15));
end

function restoreInitialLevelBody(bodyJoint, skeleton)
%RESTOREINITIALLEVELBODY Return the joint targets to the nominal level pose.
set_param(bodyJoint, 'PyPositionTargetValue', num2str( ...
    skeleton.geometry.legRadialNominal + skeleton.geometry.wheelRadius, 15));
set_param(bodyJoint, 'SphPositionTargetRotationMethod', 'None');
end

function metrics = evaluateOpenLoopMetrics(result, skeleton)
%EVALUATEOPENLOOPMETRICS Truth-derived scalar evidence per open-loop case.
z = result.truth;
time = result.time;
pos = squeeze(z.bodyPosition.Data);
if isvector(pos)
    pos = pos(:).';
end
height = pos(3, :);
metrics = struct();
metrics.initialHeight = height(1);
metrics.maxHeightRise = max(height) - height(1);
metrics.finalHeight = height(end);

quat = squeeze(z.bodyOrientationQuat.Data);
if min(size(quat)) > 1
    quat = reshape(quat, 4, []);
end
roll = zeros(1, size(quat, 2));
pitch = zeros(1, size(quat, 2));
for k = 1:size(quat, 2)
    e = quaternionToEuler321(quat(:, k));
    roll(k) = e(1);
    pitch(k) = e(2);
end
metrics.maxAbsRoll = max(abs(roll));
metrics.finalRoll = roll(end);
metrics.maxAbsPitch = max(abs(pitch));
metrics.finalPitch = pitch(end);
metrics.rollTrace = roll;
metrics.pitchTrace = pitch;

normal = squeeze(z.contactNormalForce.Data);
if size(normal, 2) ~= numel(time)
    normal = reshape(normal, 4, []);
end
metrics.contactNormalForce = normal;
metrics.totalNormalForce = sum(normal, 1);
footHeight = squeeze(z.footPosition.Data);
footHeight = reshape(footHeight, 4, 3, []);
metrics.minFootClearancePostLaunch = inf;
idxPost = find(time >= 0.05);
if strcmp(result.caseName, 'symmetricExtension') && ~isempty(idxPost)
    airborne = idxPost(metrics.totalNormalForce(idxPost) < 1.0);
    if ~isempty(airborne)
        metrics.minFootClearancePostLaunch = min(squeeze(footHeight(:, 3, airborne)), [], 'all');
    end
end
metrics.minTotalNormalPost005 = min(metrics.totalNormalForce(idxPost));
metrics.maxTotalNormal = max(metrics.totalNormalForce);
metrics.frameMassCheck = skeleton.massFrame;
end

function e = quaternionToEuler321(q)
%QUATERNIONTOEULER321 Roll/pitch/yaw from scalar-first quaternion.
w = q(1); x = q(2); y = q(3); zv = q(4);
sinr = 2 * (w * x + y * zv);
cosr = 1 - 2 * (x * x + y * y);
roll = atan2(sinr, cosr);
sinp = 2 * (w * y - zv * x);
sinp = max(-1, min(1, sinp));
pitch = asin(sinp);
siny = 2 * (w * zv + x * y);
cosy = 1 - 2 * (y * y + zv * zv);
yaw = atan2(siny, cosy);
e = [roll; pitch; yaw];
end
