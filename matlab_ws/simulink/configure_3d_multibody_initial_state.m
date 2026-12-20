function restore = configure_3d_multibody_initial_state(state, modelName, plantName)
%CONFIGURE_3D_MULTIBODY_INITIAL_STATE Set 4-leg harness initial state in memory.
%   STATE uses public robot coordinates (x forward, y left, z up). Joint rows
%   are [hipRoll hipPitch kneeAbsolute] and actuatorTorque rows are legs with
%   columns [hipRoll hipPitch knee wheel]. The function only changes loaded
%   block parameters and returns enough information for restoration; model
%   files are not saved.

if nargin < 2 || isempty(modelName)
    modelName = 'tachikoma_3d_mb_closed_loop';
end
if nargin < 3 || isempty(plantName)
    plantName = 'tachikoma_3d_mb_plant';
end

rootDir = resolve_tachikoma_matlab_ws();
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','control/mode','evaluation','simulink'}
    addpath(fullfile(rootDir, rel{1}));
end
load_system(plantName);
load_system(modelName);

restore = struct();
restore.modelName = modelName;
restore.plantName = plantName;
restore.entries = {};

bodyBlock = [plantName '/Body 6DOF Joint'];
simPosition = [state.x, state.z, -state.y];
simVelocity = [state.vx, state.vz, -state.vy];
bodyParams = { ...
    'PxPositionTargetValue', num2str(simPosition(1), 15); ...
    'PyPositionTargetValue', num2str(simPosition(2), 15); ...
    'PzPositionTargetValue', num2str(simPosition(3), 15); ...
    'PxVelocityTargetValue', num2str(simVelocity(1), 15); ...
    'PyVelocityTargetValue', num2str(simVelocity(2), 15); ...
    'PzVelocityTargetValue', num2str(simVelocity(3), 15)};
for k = 1:size(bodyParams, 1)
    restore = setBlockParamRestore(restore, bodyBlock, bodyParams{k, 1}, bodyParams{k, 2});
end

S = [1, 0, 0; 0, 0, -1; 0, 1, 0];
if isfield(state, 'euler')
    RRobot = eulerToRotationMatrix3D(state.euler(:));
elseif isfield(state, 'quaternion')
    RRobot = quatToRotationMatrix3D(state.quaternion(:));
else
    RRobot = eye(3);
end
RSim = S.' * RRobot * S;
restore = setBlockParamRestore(restore, bodyBlock, 'SphPositionTargetRotationMethod', 'RotationMatrix');
restore = setBlockParamRestore(restore, bodyBlock, 'SphPositionTargetRotationMatrix', mat2str(RSim, 15));

if isfield(state, 'bodyOmega')
    omegaRobot = state.bodyOmega(:);
else
    omegaRobot = zeros(3, 1);
end
omegaSim = S.' * omegaRobot;
restore = setBlockParamRestore(restore, bodyBlock, 'SphVelocityTargetSpecify', 'on');
restore = setBlockParamRestore(restore, bodyBlock, 'SphVelocityTargetInFollowerFrame', 'on');
restore = setBlockParamRestore(restore, bodyBlock, 'SphVelocityTargetValue', mat2str(rad2deg(omegaSim.'), 15));

legNames = {'front left leg', 'front right leg', 'rear left leg', 'rear right leg'};
for leg = 1:4
    legPath = [plantName '/' legNames{leg}];
    q = state.jointPosition(leg, :);
    qd = state.jointVelocity(leg, :);
    hipBlock = [legPath '/hip roll pitch joint'];
    kneeBlock = [legPath '/knee relative joint'];
    wheelBlock = [legPath '/wheel joint'];
    jointParams = { ...
        hipBlock, 'RxPositionTargetValue', num2str(rad2deg(q(1)), 15); ...
        hipBlock, 'RxVelocityTargetSpecify', 'on'; ...
        hipBlock, 'RxVelocityTargetValue', num2str(rad2deg(qd(1)), 15); ...
        hipBlock, 'RyPositionTargetValue', num2str(rad2deg(q(2)), 15); ...
        hipBlock, 'RyVelocityTargetSpecify', 'on'; ...
        hipBlock, 'RyVelocityTargetValue', num2str(rad2deg(qd(2)), 15); ...
        kneeBlock, 'PositionTargetValue', num2str(rad2deg(q(3) - q(2)), 15); ...
        kneeBlock, 'VelocityTargetSpecify', 'on'; ...
        kneeBlock, 'VelocityTargetValue', num2str(rad2deg(qd(3) - qd(2)), 15)};
    for k = 1:size(jointParams, 1)
        restore = setBlockParamRestore(restore, jointParams{k, 1}, jointParams{k, 2}, jointParams{k, 3});
    end
    if isfield(state, 'wheelRate')
        restore = setBlockParamRestore(restore, wheelBlock, 'VelocityTargetSpecify', 'on');
        restore = setBlockParamRestore(restore, wheelBlock, 'VelocityTargetValue', ...
            num2str(rad2deg(state.wheelRate(leg)), 15));
    end

    if isfield(state, 'actuatorTorque')
        actuatorNames = {'hip roll actuator', 'hip pitch actuator', 'knee actuator', 'wheel actuator'};
        for a = 1:4
            torqueBlock = [legPath '/' actuatorNames{a} '/torque state'];
            restore = setBlockParamRestore(restore, torqueBlock, 'InitialCondition', ...
                num2str(state.actuatorTorque(leg, a), 15));
        end
    end
end

if isfield(state, 'estVector')
    estBlock = [modelName '/estimator state delay'];
    restore = setBlockParamRestore(restore, estBlock, 'InitialCondition', ...
        mat2str(state.estVector(:), 15));
end
if isfield(state, 'ctrlVector')
    ctrlBlock = [modelName '/controller state delay'];
    restore = setBlockParamRestore(restore, ctrlBlock, 'InitialCondition', ...
        mat2str(state.ctrlVector(:), 15));
end
end

function restore = setBlockParamRestore(restore, block, param, value)
restore.entries(end+1, :) = {block, param, get_param(block, param)};
set_param(block, param, value);
end
