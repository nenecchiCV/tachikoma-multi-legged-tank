function modelPath = build_tachikoma_3d_multibody(modelName, outputDir, legLibraryName)
%BUILD_TACHIKOMA_3D_MULTIBODY Build the independent four-leg 3-D plant.
%   Simulation coordinates are x-forward, y-up, z-right. The public truth bus
%   and measurement conversion use robot coordinates x-forward, y-left, z-up.
%   Each wheel has independent smooth contact against the lower floor and the
%   upper step brick; the step brick geometry includes the vertical riser, so
%   side-wall forces are sensed in the same normal-force vector.

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_3d_mb_plant';
end
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(rootDir, 'plant'));
addpath(fullfile(rootDir, 'plant', 'actuator'));
addpath(fullfile(rootDir, 'plant', 'contact'));
addpath(fullfile(rootDir, 'plant', 'multibody'));
addpath(fullfile(rootDir, 'estimation'));
addpath(fullfile(rootDir, 'control'));
addpath(fullfile(rootDir, 'simulink'));
if nargin < 2 || isempty(outputDir)
    outputDir = fullfile(rootDir, 'simulink', 'multibody');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end
if nargin < 3 || isempty(legLibraryName)
    legLibraryName = 'tachikoma_3d_leg_library';
end

skeleton = tachikomaSkeletonParams();
contact = tachikomaContactParams();
defineTachikomaBuses();
legLibraryPath = fullfile(char(outputDir), [legLibraryName '.slx']);
if ~isfile(legLibraryPath)
    build_tachikoma_3d_leg_library(legLibraryName, outputDir);
end
load_system(legLibraryPath);

modelPath = fullfile(char(outputDir), [modelName '.slx']);
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if isfile(modelPath)
    delete(modelPath);
end

new_system(modelName);
open_system(modelName);
set_param(modelName, ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode23t', ...
    'MaxStep', num2str(contact.maxStep), ...
    'RelTol', num2str(contact.relativeTolerance), ...
    'StopTime', '0.8', ...
    'PreLoadFcn', 'defineTachikomaBuses(); tachikomaScenarioDefaults();');

g = skeleton.geometry;

% Core multibody utility blocks.
world = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/World Frame'], ...
    'World Frame', [30 250 70 280]);
solver = addSmBlock(modelName, ['nesl_utility/Solver' newline 'Configuration'], ...
    'Solver Configuration', [30 320 90 360]);
mech = addSmBlock(modelName, ['sm_lib/Utilities/Mechanism' newline 'Configuration'], ...
    'Mechanism Configuration', [30 400 100 435]);
set_param(mech, 'GravityVector', '[0 -9.80665 0]');
connectPhysical(modelName, world, 'RConn', 1, solver, 'RConn', 1);
connectPhysical(modelName, world, 'RConn', 1, mech, 'RConn', 1);

% Body 6-DOF joint and torso. The model-body frame is x-forward/y-up/z-right;
% conversion to the public robot frame is done in the measurement/truth pack.
bodyJoint = addSmBlock(modelName, 'sm_lib/Joints/6-DOF Joint', 'Body 6DOF Joint', [170 245 235 310]);
set_param(bodyJoint, ...
    'PxPositionTargetSpecify', 'on', 'PxPositionTargetValue', 'tachikomaInitialBodyPositionSim(1)', ...
    'PyPositionTargetSpecify', 'on', 'PyPositionTargetValue', 'tachikomaInitialBodyPositionSim(2)', ...
    'PzPositionTargetSpecify', 'on', 'PzPositionTargetValue', 'tachikomaInitialBodyPositionSim(3)', ...
    'PxVelocityTargetSpecify', 'on', 'PxVelocityTargetValue', 'tachikomaInitialBodyVelocitySim(1)', ...
    'PyVelocityTargetSpecify', 'on', 'PyVelocityTargetValue', 'tachikomaInitialBodyVelocitySim(2)', ...
    'PzVelocityTargetSpecify', 'on', 'PzVelocityTargetValue', 'tachikomaInitialBodyVelocitySim(3)', ...
    'SphPositionTargetSpecify', 'on', 'SphPositionTargetRotationMethod', 'RotationMatrix', ...
    'SphPositionTargetRotationMatrix', 'tachikomaInitialBodyRotationSim', ...
    'SphVelocityTargetSpecify', 'on', 'SphVelocityTargetValue', '[0 0 0]');
connectPhysical(modelName, world, 'RConn', 1, bodyJoint, 'LConn', 1);

torso = addSmBlock(modelName, 'sm_lib/Body Elements/Brick Solid', 'Torso Assembly', [310 245 375 305]);
torsoMassExpr = sprintf('tachikomaMassScale*%.15g', skeleton.bodyMasses.torsoAssembly);
torsoInertiaExpr = sprintf('[%s/12*(%.15g^2+%.15g^2) %s/12*(%.15g^2+%.15g^2) %s/12*(%.15g^2+%.15g^2)]', ...
    torsoMassExpr, g.bodyHeight, g.bodyWidth, ...
    torsoMassExpr, g.bodyLength, g.bodyWidth, ...
    torsoMassExpr, g.bodyLength, g.bodyHeight);
set_param(torso, ...
    'BrickDimensions', mat2str([g.bodyLength, g.bodyHeight, g.bodyWidth], 15), ...
    'InertiaType', 'Custom', 'Mass', torsoMassExpr, ...
    'CenterOfMass', 'tachikomaComOffsetSim', ...
    'MomentsOfInertia', torsoInertiaExpr, 'ProductsOfInertia', '[0 0 0]', ...
    'GraphicDiffuseColor', '[0.20 0.45 0.85]');
connectPhysical(modelName, bodyJoint, 'RConn', 1, torso, 'RConn', 1);

% Exogenous body force/torque disturbance. The time-dependent amplitudes are
% scenario variables; the production default is exactly zero. Force and torque
% are resolved in the world frame and use simulation coordinates.
add_block('simulink/Sources/Clock', [modelName '/disturbance time'], ...
    'Position', [420 205 450 225]);
add_block('simulink/Sources/Constant', [modelName '/disturbance parameters'], ...
    'Value', 'tachikomaBodyDisturbanceParams', 'Position', [420 235 470 255]);
add_block('simulink/Signal Routing/Mux', [modelName '/disturbance input mux'], ...
    'Inputs', '2', 'Position', [490 210 510 255]);
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', ...
    [modelName '/body disturbance profile'], 'MATLABFcn', 'slTachikomaBodyDisturbance', ...
    'OutputDimensions', '6', 'SampleTime', '-1', 'Position', [530 205 610 260]);
add_block('simulink/Signal Routing/Demux', [modelName '/disturbance demux'], ...
    'Outputs', '6', 'Position', [630 205 650 325]);
add_line(modelName, 'disturbance time/1', 'disturbance input mux/1', 'autorouting', 'on');
add_line(modelName, 'disturbance parameters/1', 'disturbance input mux/2', 'autorouting', 'on');
add_line(modelName, 'disturbance input mux/1', 'body disturbance profile/1', 'autorouting', 'on');
add_line(modelName, 'body disturbance profile/1', 'disturbance demux/1', 'autorouting', 'on');
externalForce = addSmBlock(modelName, ['sm_lib/Forces and' newline 'Torques/External Force' newline 'and Torque'], ...
    'body disturbance force torque', [820 205 880 275]);
set_param(externalForce, ...
    'EnableForceX', 'on', 'EnableForceY', 'on', 'EnableForceZ', 'on', ...
    'EnableTorqueX', 'on', 'EnableTorqueY', 'on', 'EnableTorqueZ', 'on', ...
    'ForceResolutionFrame', 'World', 'TorqueResolutionFrame', 'World');
connectPhysical(modelName, torso, 'RConn', 1, externalForce, 'RConn', 1);
distUnits = {'N', 'N', 'N', 'N*m', 'N*m', 'N*m'};
for k = 1:6
    convName = sprintf('disturbance ps %d', k);
    conv = add_block('nesl_utility/Simulink-PS Converter', [modelName '/' convName], ...
        'Unit', distUnits{k}, 'Position', [700 195+22*k 745 213+22*k]);
    add_line(modelName, sprintf('disturbance demux/%d', k), [convName '/1'], 'autorouting', 'on');
    convPh = get_param(conv, 'PortHandles');
    eftPh = get_param(externalForce, 'PortHandles');
    add_line(modelName, convPh.RConn(1), eftPh.LConn(k), 'autorouting', 'on');
end

% Floor and upper-step geometry. Width is the lateral z dimension in simulation coordinates.
stepX = 3.0;
stepH = 0.40;

lowerXform = addTransform3D(modelName, 'Lower Floor Offset', [150 500 210 545], ...
    'tachikomaFloorTranslation', 'tachikomaFloorRotation');
connectPhysical(modelName, world, 'RConn', 1, lowerXform, 'LConn', 1);
lowerFloor = addSmBlock(modelName, 'sm_lib/Body Elements/Brick Solid', ...
    'Lower Floor Geometry', [260 495 340 555]);
set_param(lowerFloor, ...
    'BrickDimensions', 'tachikomaFloorDimensions', ...
    'Density', '1000', 'ExportEntireGeometry', 'on', ...
    'GraphicDiffuseColor', '[0.45 0.45 0.45]');
connectPhysical(modelName, lowerXform, 'RConn', 1, lowerFloor, 'RConn', 1);

upperXform = addTransform3D(modelName, 'Step Block Offset', [150 590 210 635], ...
    'tachikomaStepTranslation');
connectPhysical(modelName, world, 'RConn', 1, upperXform, 'LConn', 1);
upperStep = addSmBlock(modelName, 'sm_lib/Body Elements/Brick Solid', ...
    'Step Geometry', [260 585 340 645]);
set_param(upperStep, ...
    'BrickDimensions', 'tachikomaStepDimensions', ...
    'Density', '1000', 'ExportEntireGeometry', 'on', ...
    'GraphicDiffuseColor', '[0.65 0.55 0.40]');
connectPhysical(modelName, upperXform, 'RConn', 1, upperStep, 'RConn', 1);

% Command bus input. Every leg receives independent actuator commands.
add_block('simulink/Sources/In1', [modelName '/u'], ...
    'OutDataTypeStr', 'Bus: TachikomaCommandBus', ...
    'UseBusObject', 'on', 'BusObject', 'TachikomaCommandBus', ...
    'Position', [40 40 70 60]);
add_block('simulink/Signal Routing/Bus Selector', [modelName '/command bus select'], ...
    'OutputSignals', 'hipRollTorqueCmd,hipPitchTorqueCmd,kneeTorqueCmd,wheelTorqueCmd', ...
    'Position', [105 20 145 85]);
add_line(modelName, 'u/1', 'command bus select/1', 'autorouting', 'on');
cmdDemuxNames = {'hip roll command demux', 'hip pitch command demux', 'knee command demux', 'wheel command demux'};
for k = 1:4
    add_block('simulink/Signal Routing/Demux', [modelName '/' cmdDemuxNames{k}], ...
        'Outputs', '4', 'Position', [190 15+35*k 210 40+35*k]);
    add_line(modelName, sprintf('command bus select/%d', k), sprintf('%s/1', cmdDemuxNames{k}), 'autorouting', 'on');
end

% Four hip anchors in model coordinates. Robot y-left maps to simulation z-right
% with a sign inversion; hip z is zero in the nominal skeleton.
legNames = {'front left leg', 'front right leg', 'rear left leg', 'rear right leg'};
legBlocks = cell(4, 1);
hipAnchors = cell(4, 1);
legY = [430, 560, 690, 820];
for leg = 1:4
    hipRobot = g.hipPositions(leg, :);
    hipSim = [hipRobot(1), hipRobot(3), -hipRobot(2)];
    hipAnchors{leg} = addTransform3D(modelName, sprintf('%s hip anchor', legNames{leg}), ...
        [350 legY(leg) 410 legY(leg)+45], hipSim);
    connectPhysical(modelName, bodyJoint, 'RConn', 1, hipAnchors{leg}, 'LConn', 1);
    if leg <= 2
        sourceBlock = [legLibraryName '/Tachikoma Front Leg 3D'];
    else
        sourceBlock = [legLibraryName '/Tachikoma Rear Leg 3D'];
    end
    legBlocks{leg} = add_block(sourceBlock, [modelName '/' legNames{leg}], ...
        'Position', [500 legY(leg) 610 legY(leg)+95]);
    connectPhysical(modelName, hipAnchors{leg}, 'RConn', 1, legBlocks{leg}, 'LConn', 1);
    connectPhysical(modelName, lowerFloor, 'LConn', 1, legBlocks{leg}, 'LConn', 2);
    connectPhysical(modelName, upperStep, 'LConn', 1, legBlocks{leg}, 'LConn', 3);
    connectPhysical(modelName, world, 'RConn', 1, legBlocks{leg}, 'LConn', 4);
    for channel = 1:4
        add_line(modelName, sprintf('%s/%d', cmdDemuxNames{channel}, leg), ...
            sprintf('%s/%d', legNames{leg}, channel), 'autorouting', 'on');
    end
end

% Body sensors. Separate transform-sensor instances keep physical-signal port
% ordering unambiguous. Rotation matrices are reshaped to a flat vector before muxing.
bodyRotSensor = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    'body rotation sensor', [300 330 370 385]);
set_param(bodyRotSensor, 'MeasurementFrame', 'World', 'SenseR', 'on');
bodyOmegaSensor = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    'body angular velocity sensor', [300 400 370 455]);
set_param(bodyOmegaSensor, 'MeasurementFrame', 'Follower', 'SenseOmega', 'on');
bodyAccelSensor = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    'body acceleration sensor', [300 470 370 525]);
set_param(bodyAccelSensor, 'MeasurementFrame', 'World', 'SenseXYZDDot', 'on');
bodyPosSensor = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    'body position sensor', [300 540 370 595]);
set_param(bodyPosSensor, 'MeasurementFrame', 'World', 'SenseXYZ', 'on');
bodyVelSensor = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    'body velocity sensor', [300 610 370 665]);
set_param(bodyVelSensor, 'MeasurementFrame', 'World', 'SenseXYZDot', 'on');
bodySensors = {bodyRotSensor, bodyOmegaSensor, bodyAccelSensor, bodyPosSensor, bodyVelSensor};
for k = 1:numel(bodySensors)
    connectPhysical(modelName, world, 'RConn', 1, bodySensors{k}, 'LConn', 1);
    connectPhysical(modelName, bodyJoint, 'RConn', 1, bodySensors{k}, 'RConn', 1);
end

add_block('simulink/Signal Routing/Mux', [modelName '/multibody sensor mux'], ...
    'Inputs', '9', 'Position', [1040 390 1060 620]);
addPsOut(modelName, bodyRotSensor, 2, 'body rotation matrix raw', '1', [450 335 500 360]);
add_block('simulink/Math Operations/Reshape', [modelName '/body rotation vector reshape'], ...
    'OutputDimensionality', '1-D array', 'Position', [550 335 600 360]);
add_line(modelName, 'body rotation matrix raw/1', 'body rotation vector reshape/1', 'autorouting', 'on');
connectMuxLine(modelName, 'body rotation vector reshape', 1);

bodySensorSpecs = { ...
    bodyOmegaSensor, 'body angular velocity raw', 'rad/s', 2, [450 405 500 430]; ...
    bodyAccelSensor, 'body acceleration raw', 'm/s^2', 3, [450 475 500 500]; ...
    bodyPosSensor, 'body position raw', 'm', 4, [450 545 500 570]; ...
    bodyVelSensor, 'body velocity raw', 'm/s', 5, [450 615 500 640]};
for k = 1:size(bodySensorSpecs, 1)
    addPsOut(modelName, bodySensorSpecs{k, 1}, 2, bodySensorSpecs{k, 2}, bodySensorSpecs{k, 3}, bodySensorSpecs{k, 5});
    connectMuxLine(modelName, bodySensorSpecs{k, 2}, bodySensorSpecs{k, 4});
end
for leg = 1:4
    connectMuxLine(modelName, legNames{leg}, 5 + leg);
end

add_block('simulink/Sinks/Out1', [modelName '/sens'], 'Position', [1120 475 1150 495]);
add_line(modelName, 'multibody sensor mux/1', 'sens/1', 'autorouting', 'on');

% Truth bus z. The element widths are identical to the planar truth bus.
addInterpreted3D(modelName, 'truth bus vector pack', 'slPack3DTruthVector', 113, [1110 520 1200 610]);
add_block('simulink/Signal Routing/Demux', [modelName '/truth element demux'], ...
    'Outputs', '[3 4 3 3 12 12 4 12 12 16 16 16]', 'Position', [1240 460 1260 680]);
add_block('simulink/Signal Routing/Bus Creator', [modelName '/truth bus creator'], ...
    'Inputs', '12', 'OutDataTypeStr', 'Bus: TachikomaTruthBus', ...
    'UseBusObject', 'on', 'BusObject', 'TachikomaTruthBus', 'NonVirtualBus', 'on', ...
    'Position', [1460 460 1490 680]);
add_block('simulink/Sinks/Out1', [modelName '/z'], ...
    'OutDataTypeStr', 'Bus: TachikomaTruthBus', 'UseBusObject', 'on', 'BusObject', 'TachikomaTruthBus', ...
    'Position', [1560 550 1590 570]);
add_line(modelName, 'multibody sensor mux/1', 'truth bus vector pack/1', 'autorouting', 'on');
add_line(modelName, 'truth bus vector pack/1', 'truth element demux/1', 'autorouting', 'on');
reshapeDims = {[], [], [], [], [4 3], [4 3], [], [4 3], [4 3], [4 4], [4 4], [4 4]};
truthNames = {'bodyPosition','bodyOrientationQuat','bodyLinearVelocity','bodyAngularVelocity','footPosition','footVelocity','contactNormalForce','contactTangentForce','wallContactForce','actuatorTorque','actuatorSaturation','actuatorPower'};
for k = 1:12
    src = sprintf('truth element demux/%d', k);
    if isempty(reshapeDims{k})
        dst = src;
    else
        rname = sprintf('truth reshape %d', k);
        add_block('simulink/Math Operations/Reshape', [modelName '/' rname], ...
            'OutputDimensionality', 'Customize', 'OutputDimensions', mat2str(reshapeDims{k}), ...
            'Position', [1320 450+18*k 1370 464+18*k]);
        add_line(modelName, src, [rname '/1'], 'autorouting', 'on');
        dst = [rname '/1'];
    end
    hTruth = add_line(modelName, dst, sprintf('truth bus creator/%d', k), 'autorouting', 'on');
    set(hTruth, 'Name', truthNames{k});
end
add_line(modelName, 'truth bus creator/1', 'z/1', 'autorouting', 'on');

annotationObj = Simulink.Annotation(modelName, sprintf([ ...
    'Independent four-leg 3D Simscape Multibody plant. Simulation coordinates: x forward, y up, z right. ', ...
    'Public measurement/truth conversion uses robot coordinates x forward, y left, z up. ', ...
    'Each leg has hip roll/pitch, ideal absolute-angle knee drive, wheel drive, and independent ', ...
    'lower-floor/step contact with full 3D stick-slip friction. Step x=%.2f m, height=%.2f m.'], stepX, stepH));
annotationObj.Position = [120 135 820 205];
save_system(modelName, modelPath);
close_system(modelName, 0);
load_system(modelPath);
set_param(modelName, 'SimscapeLogType', 'none');
set_param(modelName, 'SimMechanicsOpenEditorOnUpdate', 'off');
save_system(modelName, modelPath);
fprintf('3D multibody model written: %s\n', modelPath);
end

function blk = addSmBlock(modelName, libraryPath, name, position)
blk = add_block(libraryPath, [modelName '/' name], 'Position', position);
end

function blk = addTransform3D(modelName, name, position, offset, rotationMatrix)
blk = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/Rigid' newline 'Transform'], name, position);
if isnumeric(offset)
    offsetValue = mat2str(offset, 15);
else
    offsetValue = char(offset);
end
set_param(blk, 'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', offsetValue);
if nargin >= 5 && ~isempty(rotationMatrix)
    if isnumeric(rotationMatrix)
        rotationValue = mat2str(rotationMatrix, 15);
    else
        rotationValue = char(rotationMatrix);
    end
    set_param(blk, 'RotationMethod', 'RotationMatrix', 'RotationMatrix', rotationValue);
end
end

function ps = addPsOut(modelName, sourceBlock, rconnIndex, name, unit, position)
ph = get_param(sourceBlock, 'PortHandles');
ps = add_block('nesl_utility/PS-Simulink Converter', [modelName '/' name], 'Unit', unit, 'Position', position);
psPh = get_param(ps, 'PortHandles');
add_line(modelName, ph.RConn(rconnIndex), psPh.LConn(1), 'autorouting', 'on');
end

function connectPhysical(modelName, blockA, portTypeA, indexA, blockB, portTypeB, indexB)
phA = get_param(blockA, 'PortHandles');
phB = get_param(blockB, 'PortHandles');
add_line(modelName, phA.(portTypeA)(indexA), phB.(portTypeB)(indexB), 'autorouting', 'on');
end

function connectMuxLine(modelName, sourceName, muxPort, sourcePort)
if nargin < 4
    sourcePort = 1;
end
add_line(modelName, sprintf('%s/%d', sourceName, sourcePort), sprintf('multibody sensor mux/%d', muxPort), 'autorouting', 'on');
end

function block = addInterpreted3D(modelName, name, functionName, outputWidth, position)
block = add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', [modelName '/' name], ...
    'MATLABFcn', functionName, 'OutputDimensions', num2str(outputWidth), 'SampleTime', '-1', 'Position', position);
end
