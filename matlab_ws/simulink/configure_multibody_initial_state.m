function restore = configure_multibody_initial_state(state, modelName, plantName)
%CONFIGURE_MULTIBODY_INITIAL_STATE Set harness and plant initial state in memory.
%   STATE uses body x/z/theta/vx/vz/omega plus equivalent front/rear leg
%   length, angle, length rate, and angle rate. Optional wheel and actuator
%   states make the initialized phase benches production-representative. The function returns a struct
%   of original block parameters; restore_multibody_initial_state() applies
%   the inverse. Nothing is saved to the model files.

if nargin < 2 || isempty(modelName)
    modelName = 'tachikoma_multibody_closed_loop';
end
if nargin < 3 || isempty(plantName)
    plantName = 'tachikoma_planar_multibody';
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','evaluation','simulink'}
    addpath(fullfile(rootDir, rel{1}));
end

p = tachikomaFrameParams();
cp = tachikomaControllerParams('multibody');
load_system(plantName);
load_system(modelName);

restore = struct();
restore.modelName = modelName;
restore.plantName = plantName;
restore.entries = {};

bodyBlock = [plantName '/Body Planar Joint'];
bodyParams = { ...
    'PxPositionTargetValue', num2str(state.x, 15); ...
    'PyPositionTargetValue', num2str(state.z, 15); ...
    'RzPositionTargetValue', num2str(rad2deg(state.theta), 15); ...
    'PxVelocityTargetValue', num2str(state.vx, 15); ...
    'PyVelocityTargetValue', num2str(state.vz, 15); ...
    'RzVelocityTargetValue', num2str(rad2deg(state.omega), 15)};
for k = 1:size(bodyParams, 1)
    restore.entries(end+1, :) = {bodyBlock, bodyParams{k, 1}, get_param(bodyBlock, bodyParams{k, 1})};
    set_param(bodyBlock, bodyParams{k, 1}, bodyParams{k, 2});
end

legLength = p.skeleton.geometry.thighLength;
for side = 1:2
    if side == 1
        prefix = 'front';
        len = state.lenFront;
        ang = state.angFront;
        lenRate = state.lenRateFront;
        angRate = state.angRateFront;
        elbowSign = 1.0;
    else
        prefix = 'rear';
        len = state.lenRear;
        ang = state.angRear;
        lenRate = state.lenRateRear;
        angRate = state.angRateRear;
        elbowSign = -1.0;
    end

    alpha = acos(min(max(len / (2 * legLength), -1), 1));
    alphaRate = -lenRate / max(2 * legLength * sin(alpha), 1e-9);
    hipAngle = ang + elbowSign * alpha;
    kneeRelAngle = -elbowSign * 2 * alpha;
    hipRate = angRate + elbowSign * alphaRate;
    kneeRelRate = -elbowSign * 2 * alphaRate;

    hipBlock = [plantName '/' prefix ' hip pitch joint'];
    kneeBlock = [plantName '/' prefix ' knee relative joint'];
    jointParams = { ...
        hipBlock, 'PositionTargetValue', num2str(rad2deg(hipAngle), 15); ...
        hipBlock, 'VelocityTargetSpecify', 'on'; ...
        hipBlock, 'VelocityTargetValue', num2str(rad2deg(hipRate), 15); ...
        kneeBlock, 'PositionTargetValue', num2str(rad2deg(kneeRelAngle), 15); ...
        kneeBlock, 'VelocityTargetSpecify', 'on'; ...
        kneeBlock, 'VelocityTargetValue', num2str(rad2deg(kneeRelRate), 15)};
    for k = 1:size(jointParams, 1)
        restore.entries(end+1, :) = {jointParams{k, 1}, jointParams{k, 2}, ...
            get_param(jointParams{k, 1}, jointParams{k, 2})};
        set_param(jointParams{k, 1}, jointParams{k, 2}, jointParams{k, 3});
    end

    if side == 1 && isfield(state, 'wheelRateFront')
        wheelRate = state.wheelRateFront;
    elseif side == 2 && isfield(state, 'wheelRateRear')
        wheelRate = state.wheelRateRear;
    else
        wheelRate = 0.0;
    end
    wheelBlock = [plantName '/' prefix ' wheel joint'];
    wheelParams = { ...
        'VelocityTargetSpecify', 'on'; ...
        'VelocityTargetValue', num2str(rad2deg(wheelRate), 15)};
    for k = 1:size(wheelParams, 1)
        restore.entries(end+1, :) = {wheelBlock, wheelParams{k, 1}, ...
            get_param(wheelBlock, wheelParams{k, 1})};
        set_param(wheelBlock, wheelParams{k, 1}, wheelParams{k, 2});
    end
end

if isfield(state, 'actuatorTorque')
    actuatorNames = {'frontHip','rearHip','frontKnee','rearKnee','frontWheel','rearWheel'};
    for k = 1:numel(actuatorNames)
        torqueBlock = [plantName '/' actuatorNames{k} ' actuator/torque state'];
        restore.entries(end+1, :) = {torqueBlock, 'InitialCondition', ...
            get_param(torqueBlock, 'InitialCondition')};
        set_param(torqueBlock, 'InitialCondition', num2str(state.actuatorTorque(k), 15));
    end
end

est = initFrameEstimator(p);
est.x = state.x;
est.z = state.z;
est.theta = state.theta;
est.vx = state.vx;
est.vz = state.vz;
est.omega = state.omega;
est.biasA = zeros(2, 1);
est.biasG = 0.0;
est.calibTime = 1.0;
est.calibrated = true;
est.len = [state.lenFront; state.lenRear];
est.ang = [state.angFront; state.angRear];
est.lenRate = [state.lenRateFront; state.lenRateRear];
est.angRate = [state.angRateFront; state.angRateRear];
est.relX = est.len .* sin(est.ang);
est.relVX = est.lenRate .* sin(est.ang) + est.len .* est.angRate .* cos(est.ang);
est.contact = [false; false];
est.contactOnTime = [0.0; 0.0];
est.contactOffTime = [0.05; 0.05];
est.airTime = max(0.0, state.flightTime);
est.stepX = p.stepX;
est.stepDist = p.stepX - (state.x + p.stepSensorX);
est.stepHeight = p.stepHeight;
est.stepConfidence = 3;
if isfield(state, 'estVector')
    est = slUnpackFrameEstimator(state.estVector(:));
end
est.stepKnown = isfinite(est.stepDist);
est.meanLen = mean(est.len);
est.meanLenRate = mean(est.lenRate);
est.anyContact = any(est.contact);
est.bothContacts = all(est.contact);

ctrl = initFrameController(cp);
if isfield(state, 'controllerMode')
    ctrl.mode = state.controllerMode;
else
    ctrl.mode = cp.modeFlight;
end
if isfield(state, 'modeTime')
    ctrl.tMode = state.modeTime;
else
    ctrl.tMode = state.flightTime;
end
if isfield(state, 'zGround')
    ctrl.zGround = state.zGround;
else
    ctrl.zGround = p.stepHeight;
end
ctrl.relXLand = mean(est.relX);

estBlock = [modelName '/estimator state delay'];
ctrlBlock = [modelName '/controller state delay'];
restore.entries(end+1, :) = {estBlock, 'InitialCondition', get_param(estBlock, 'InitialCondition')};
set_param(estBlock, 'InitialCondition', mat2str(slPackFrameEstimator(est), 15));
restore.entries(end+1, :) = {ctrlBlock, 'InitialCondition', get_param(ctrlBlock, 'InitialCondition')};
set_param(ctrlBlock, 'InitialCondition', mat2str(slPackFrameController(ctrl), 15));
end
