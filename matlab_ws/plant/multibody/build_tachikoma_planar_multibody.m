function modelPath = build_tachikoma_planar_multibody(modelName, outputDir)
%BUILD_TACHIKOMA_PLANAR_MULTIBODY Build the planar Simscape Multibody plant.
%   The model uses the x/y plane as the sagittal plane: x is forward and y is
%   upward. Front/rear left-right leg pairs are lumped into two rigid chains
%   with doubled link mass and doubled actuator torque. Knee actuator torque is
%   expressed in the ideal absolute-angle coordinate; the physical revolute
%   joints receive the equivalent torque pair [tauHip+tauKnee; tauKnee].

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_planar_multibody';
end

rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(rootDir, 'plant'));
addpath(fullfile(rootDir, 'plant', 'actuator'));
addpath(fullfile(rootDir, 'plant', 'contact'));
addpath(fullfile(rootDir, 'simulink'));
if nargin < 2 || isempty(outputDir)
    outputDir = fullfile(rootDir, 'plant', 'multibody');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

skeleton = tachikomaSkeletonParams();
contact = tachikomaContactParams();
defineTachikomaBuses();

actuatorLibrary = fullfile(rootDir, 'plant', 'actuator', 'tachikoma_qdd_actuator_library.slx');
if ~isfile(actuatorLibrary)
    build_qdd_actuator_library();
end
load_system(actuatorLibrary);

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
    'StopTime', '2.0');

g = skeleton.geometry;
lm = skeleton.legMasses;
rNom = g.legRadialNominal;
alpha0 = acos(rNom / (2 * g.thighLength));
bodyY0 = rNom + g.wheelRadius;

% Joint travel limits from the skeleton truth. The hip coordinate is the
% joint angle itself. The knee coordinate is the thigh-shin relative angle
% |qrel| = 2*alpha, whose 25--115 deg range reproduces the 0.22--0.39 m
% equivalent leg stroke. Spring-damper boundaries are sized so that a full
% doubled pair torque (~44 N m) penetrates under 1 deg.
jointLimit = struct( ...
    'stiffness', 5e3, 'damping', 50, 'transition', 0.05, ...
    'hip', deg2rad(skeleton.joints.hipPitch.limitDeg), ...
    'knee', deg2rad(skeleton.joints.knee.limitDeg));

% Core multibody utility blocks.
world = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/World Frame'], ...
    'World Frame', [30 260 70 290]);
solver = addSmBlock(modelName, ['nesl_utility/Solver' newline 'Configuration'], ...
    'Solver Configuration', [30 330 90 370]);
mech = addSmBlock(modelName, ['sm_lib/Utilities/Mechanism' newline 'Configuration'], ...
    'Mechanism Configuration', [30 400 100 435]);
set_param(mech, 'GravityVector', '[0 -9.80665 0]');
connectPhysical(modelName, world, 'RConn', 1, solver, 'RConn', 1);
connectPhysical(modelName, world, 'RConn', 1, mech, 'RConn', 1);

% Body planar joint and torso.
bodyJoint = addSmBlock(modelName, 'sm_lib/Joints/Planar Joint', ...
    'Body Planar Joint', [170 250 230 305]);
set_param(bodyJoint, ...
    'PxPositionTargetSpecify', 'on', 'PxPositionTargetValue', '0', ...
    'PyPositionTargetSpecify', 'on', 'PyPositionTargetValue', num2str(bodyY0, 15), ...
    'RzPositionTargetSpecify', 'on', 'RzPositionTargetValue', '0', ...
    'PxVelocityTargetSpecify', 'on', 'PxVelocityTargetValue', '0', ...
    'PyVelocityTargetSpecify', 'on', 'PyVelocityTargetValue', '0', ...
    'RzVelocityTargetSpecify', 'on', 'RzVelocityTargetValue', '0', ...
    'PxSensePosition', 'on', 'PxSenseVelocity', 'on', 'PxSenseAcceleration', 'on', ...
    'PySensePosition', 'on', 'PySenseVelocity', 'on', 'PySenseAcceleration', 'on', ...
    'RzSensePosition', 'on', 'RzSenseVelocity', 'on', 'RzSenseAcceleration', 'on');
connectPhysical(modelName, world, 'RConn', 1, bodyJoint, 'LConn', 1);

torso = addSmBlock(modelName, 'sm_lib/Body Elements/Brick Solid', ...
    'Torso Assembly', [320 245 380 300]);
set_param(torso, ...
    'BrickDimensions', mat2str([g.bodyLength, g.bodyHeight, g.bodyWidth], 15), ...
    'BasedOnType', 'Mass', 'Mass', num2str(skeleton.bodyMasses.torsoAssembly, 15), ...
    'GraphicDiffuseColor', '[0.20 0.45 0.85]');
connectPhysical(modelName, bodyJoint, 'RConn', 1, torso, 'RConn', 1);

% Floor and step geometry. The upper block includes the vertical riser face.
floorX0 = -2.0;
stepX = 3.0;
stepH = 0.40;
floorLen = stepX - floorX0;
floorCenterX = floorX0 + 0.5 * floorLen;
floorThickness = 0.10;
floorWidth = 0.80;

lowerXform = addTransform(modelName, 'Lower Floor Offset', [150 520 210 565], ...
    [floorCenterX, -0.5 * floorThickness, 0]);
connectPhysical(modelName, world, 'RConn', 1, lowerXform, 'LConn', 1);
lowerFloor = addSmBlock(modelName, 'sm_lib/Body Elements/Brick Solid', ...
    'Lower Floor Geometry', [260 515 340 575]);
set_param(lowerFloor, ...
    'BrickDimensions', mat2str([floorLen, floorThickness, floorWidth], 15), ...
    'Density', '1000', 'ExportEntireGeometry', 'on', ...
    'GraphicDiffuseColor', '[0.45 0.45 0.45]');
connectPhysical(modelName, lowerXform, 'RConn', 1, lowerFloor, 'RConn', 1);

upperLen = 4.0;
upperThickness = stepH + floorThickness;
upperCenterX = stepX + 0.5 * upperLen;
upperCenterY = stepH - 0.5 * upperThickness;
upperXform = addTransform(modelName, 'Step Block Offset', [150 610 210 655], ...
    [upperCenterX, upperCenterY, 0]);
connectPhysical(modelName, world, 'RConn', 1, upperXform, 'LConn', 1);
upperStep = addSmBlock(modelName, 'sm_lib/Body Elements/Brick Solid', ...
    'Step Geometry', [260 605 340 665]);
set_param(upperStep, ...
    'BrickDimensions', mat2str([upperLen, upperThickness, floorWidth], 15), ...
    'Density', '1000', 'ExportEntireGeometry', 'on', ...
    'GraphicDiffuseColor', '[0.65 0.55 0.40]');
connectPhysical(modelName, upperXform, 'RConn', 1, upperStep, 'RConn', 1);

% Command bus input and pair averaging.
uIn = add_block('simulink/Sources/In1', [modelName '/u'], ...
    'OutDataTypeStr', 'Bus: TachikomaCommandBus', ...
    'UseBusObject', 'on', 'BusObject', 'TachikomaCommandBus', ...
    'Position', [40 50 70 70]);
busSel = add_block('simulink/Signal Routing/Bus Selector', [modelName '/command bus select'], ...
    'OutputSignals', 'hipPitchTorqueCmd,kneeTorqueCmd,wheelTorqueCmd', ...
    'Position', [110 35 150 85]);
cmdMux = add_block('simulink/Signal Routing/Mux', [modelName '/command vector mux'], ...
    'Inputs', '3', 'Position', [190 35 205 85]);
pairCmd = addInterpreted(modelName, 'pair command average', 'slPlanarPairCommand', 6, [245 35 325 85]);
cmdDemux = add_block('simulink/Signal Routing/Demux', [modelName '/pair command demux'], ...
    'Outputs', '6', 'Position', [360 35 380 115]);
add_line(modelName, 'u/1', 'command bus select/1', 'autorouting', 'on');
add_line(modelName, 'command bus select/1', 'command vector mux/1', 'autorouting', 'on');
add_line(modelName, 'command bus select/2', 'command vector mux/2', 'autorouting', 'on');
add_line(modelName, 'command bus select/3', 'command vector mux/3', 'autorouting', 'on');
add_line(modelName, 'command vector mux/1', 'pair command average/1', 'autorouting', 'on');
add_line(modelName, 'pair command average/1', 'pair command demux/1', 'autorouting', 'on');

% Build the front and rear effective leg chains.
legs = struct();
legs.front = buildLeg(modelName, bodyJoint, world, lowerFloor, upperStep, ...
    'front', +g.hipX, +sign(g.hipX), alpha0, g, lm, contact, jointLimit, 700);
legs.rear = buildLeg(modelName, bodyJoint, world, lowerFloor, upperStep, ...
    'rear', -g.hipX, -sign(g.hipX), alpha0, g, lm, contact, jointLimit, 1050);

% Actuators. pair command demux order: frontHip, rearHip, frontKnee,
% rearKnee, frontWheel, rearWheel.
act = struct();
act.frontHip = addActuator(modelName, 'frontHip actuator', [520 705 610 785]);
act.rearHip = addActuator(modelName, 'rearHip actuator', [520 1055 610 1135]);
act.frontKnee = addActuator(modelName, 'frontKnee actuator', [520 805 610 885]);
act.rearKnee = addActuator(modelName, 'rearKnee actuator', [520 1155 610 1235]);
act.frontWheel = addActuator(modelName, 'frontWheel actuator', [520 905 610 985], 'GIM6010-8');
act.rearWheel = addActuator(modelName, 'rearWheel actuator', [520 1255 610 1335], 'GIM6010-8');
actNames = {'frontHip','rearHip','frontKnee','rearKnee','frontWheel','rearWheel'};
for k = 1:numel(actNames)
    add_line(modelName, sprintf('pair command demux/%d', k), [actNames{k} ' actuator/1'], 'autorouting', 'on');
end

% Joint-rate feedback. The knee actuator uses absolute shin rate q1dot+qrelDot.
frontHipSpeed = addPsOut(modelName, legs.front.hipJoint, 3, 'front hip speed', 'rad/s', [680 680 720 705]);
frontKneeRelSpeed = addPsOut(modelName, legs.front.kneeJoint, 3, 'front knee rel speed', 'rad/s', [680 730 720 755]);
rearHipSpeed = addPsOut(modelName, legs.rear.hipJoint, 3, 'rear hip speed', 'rad/s', [680 1030 720 1055]);
rearKneeRelSpeed = addPsOut(modelName, legs.rear.kneeJoint, 3, 'rear knee rel speed', 'rad/s', [680 1080 720 1105]);
frontWheelSpeed = addPsOut(modelName, legs.front.wheelJoint, 3, 'front wheel speed', 'rad/s', [680 880 720 905]);
rearWheelSpeed = addPsOut(modelName, legs.rear.wheelJoint, 3, 'rear wheel speed', 'rad/s', [680 1230 720 1255]);
add_block('simulink/Math Operations/Sum', [modelName '/front knee absolute speed'], 'Inputs', '++', 'Position', [770 720 790 755]);
add_block('simulink/Math Operations/Sum', [modelName '/rear knee absolute speed'], 'Inputs', '++', 'Position', [770 1070 790 1105]);
add_line(modelName, 'front hip speed/1', 'front knee absolute speed/1', 'autorouting', 'on');
add_line(modelName, 'front knee rel speed/1', 'front knee absolute speed/2', 'autorouting', 'on');
add_line(modelName, 'rear hip speed/1', 'rear knee absolute speed/1', 'autorouting', 'on');
add_line(modelName, 'rear knee rel speed/1', 'rear knee absolute speed/2', 'autorouting', 'on');
add_line(modelName, 'front hip speed/1', 'frontHip actuator/2', 'autorouting', 'on');
add_line(modelName, 'rear hip speed/1', 'rearHip actuator/2', 'autorouting', 'on');
add_block('simulink/Math Operations/Gain', [modelName '/front wheel actuator speed'], 'Gain', '-1', 'Position', [760 890 790 915]);
add_block('simulink/Math Operations/Gain', [modelName '/rear wheel actuator speed'], 'Gain', '-1', 'Position', [760 1240 790 1265]);
add_line(modelName, 'front wheel speed/1', 'front wheel actuator speed/1', 'autorouting', 'on');
add_line(modelName, 'rear wheel speed/1', 'rear wheel actuator speed/1', 'autorouting', 'on');
add_line(modelName, 'front knee absolute speed/1', 'frontKnee actuator/2', 'autorouting', 'on');
add_line(modelName, 'rear knee absolute speed/1', 'rearKnee actuator/2', 'autorouting', 'on');
add_line(modelName, 'front wheel actuator speed/1', 'frontWheel actuator/2', 'autorouting', 'on');
add_line(modelName, 'rear wheel actuator speed/1', 'rearWheel actuator/2', 'autorouting', 'on');

% One actuator model represents one physical unit; gain 2 gives pair torque.
for k = 1:numel(actNames)
    nm = actNames{k};
    add_block('simulink/Math Operations/Gain', [modelName '/' nm ' pair torque'], ...
        'Gain', '2', 'Position', [650 650+50*k 680 670+50*k]);
    add_line(modelName, [nm ' actuator/1'], [nm ' pair torque/1'], 'autorouting', 'on');
end
add_block('simulink/Math Operations/Sum', [modelName '/front hip physical torque'], 'Inputs', '++', 'Position', [830 690 850 725]);
add_block('simulink/Math Operations/Sum', [modelName '/rear hip physical torque'], 'Inputs', '++', 'Position', [830 1040 850 1075]);
add_line(modelName, 'frontHip pair torque/1', 'front hip physical torque/1', 'autorouting', 'on');
add_line(modelName, 'frontKnee pair torque/1', 'front hip physical torque/2', 'autorouting', 'on');
add_line(modelName, 'rearHip pair torque/1', 'rear hip physical torque/1', 'autorouting', 'on');
add_line(modelName, 'rearKnee pair torque/1', 'rear hip physical torque/2', 'autorouting', 'on');
connectTorque(modelName, 'front hip physical torque', legs.front.hipJoint, 'front hip torque ps', [880 690 920 715]);
connectTorque(modelName, 'frontKnee pair torque', legs.front.kneeJoint, 'front knee torque ps', [880 800 920 825]);
add_block('simulink/Math Operations/Gain', [modelName '/front wheel physical torque'], 'Gain', '-1', 'Position', [820 900 850 925]);
add_block('simulink/Math Operations/Gain', [modelName '/rear wheel physical torque'], 'Gain', '-1', 'Position', [820 1250 850 1275]);
add_line(modelName, 'frontWheel pair torque/1', 'front wheel physical torque/1', 'autorouting', 'on');
add_line(modelName, 'rearWheel pair torque/1', 'rear wheel physical torque/1', 'autorouting', 'on');
connectTorque(modelName, 'front wheel physical torque', legs.front.wheelJoint, 'front wheel torque ps', [880 900 920 925]);
connectTorque(modelName, 'rear hip physical torque', legs.rear.hipJoint, 'rear hip torque ps', [880 1040 920 1065]);
connectTorque(modelName, 'rearKnee pair torque', legs.rear.kneeJoint, 'rear knee torque ps', [880 1150 920 1175]);
connectTorque(modelName, 'rear wheel physical torque', legs.rear.wheelJoint, 'rear wheel torque ps', [880 1250 920 1275]);

sensorMux = add_block('simulink/Signal Routing/Mux', [modelName '/multibody sensor mux'], ...
    'Inputs', '53', 'Position', [1110 250 1130 800]);

% Body planar joint output order after F: px,vx,py,vy,qz,wz.
bodyNames = {'body x','body xdot','body y','body ydot','body pitch','body pitch rate'};
bodyPorts = [2 3 5 6 8 9];
bodyUnits = {'m','m/s','m','m/s','rad','rad/s'};
for k = 1:6
    addPsOut(modelName, bodyJoint, bodyPorts(k), bodyNames{k}, bodyUnits{k}, [960 250+35*k 1010 268+35*k]);
    connectMuxLine(modelName, bodyNames{k}, k);
end
accelNames = {'body xddot','body yddot','body pitch accel'};
accelPorts = [4 7 10];
accelUnits = {'m/s^2','m/s^2','rad/s^2'};
for k = 1:3
    addPsOut(modelName, bodyJoint, accelPorts(k), accelNames{k}, accelUnits{k}, [960 205+35*k 1010 223+35*k]);
    connectMuxLine(modelName, accelNames{k}, 46+k);
end
jointPosBlocks = {legs.front.hipJoint, legs.front.kneeJoint, legs.rear.hipJoint, legs.rear.kneeJoint};
jointPosNames = {'front hip position','front knee rel position','rear hip position','rear knee rel position'};
for k = 1:4
    addPsOut(modelName, jointPosBlocks{k}, 2, jointPosNames{k}, 'rad', [960 480+35*k 1010 498+35*k]);
    connectMuxLine(modelName, jointPosNames{k}, 6+k);
end
velNames = {'front hip speed','front knee rel speed','front wheel speed','rear hip speed','rear knee rel speed','rear wheel speed'};
for k = 1:6
    connectMuxLine(modelName, velNames{k}, 10+k);
end
footNames = {'front foot x','front foot y','front foot xd','front foot yd','rear foot x','rear foot y','rear foot xd','rear foot yd'};
footUnits = {'m','m','m/s','m/s','m','m','m/s','m/s'};
for k = 1:4
    addPsOut(modelName, legs.front.footSensor, 1+k, footNames{k}, footUnits{k}, [960 650+30*k 1010 666+30*k]);
    connectMuxLine(modelName, footNames{k}, 16+k);
end
for k = 1:4
    addPsOut(modelName, legs.rear.footSensor, 1+k, footNames{4+k}, footUnits{4+k}, [960 790+30*k 1010 806+30*k]);
    connectMuxLine(modelName, footNames{4+k}, 20+k);
end
contactNames = {'front lower contact force','front step contact force','rear lower contact force','rear step contact force'};
contactBlocks = {legs.front.lowerContact, legs.front.stepContact, legs.rear.lowerContact, legs.rear.stepContact};
for k = 1:4
    addPsOut(modelName, contactBlocks{k}, 2, contactNames{k}, 'N', [960 920+35*k 1010 938+35*k]);
    connectMuxLine(modelName, contactNames{k}, 24+k);
end
frictionNames = {'front lower friction force','front step friction force','rear lower friction force','rear step friction force'};
for k = 1:4
    addPsOut(modelName, contactBlocks{k}, 3, frictionNames{k}, 'N', [1060 920+35*k 1110 938+35*k]);
    connectMuxLine(modelName, frictionNames{k}, 49+k);
end
for k = 1:numel(actNames)
    nm = actNames{k};
    connectMuxLine(modelName, [nm ' pair torque'], 28+k);
    add_block('simulink/Math Operations/Gain', [modelName '/' nm ' pair power'], ...
        'Gain', '2', 'Position', [700 1390+28*k 730 1408+28*k]);
    add_line(modelName, [nm ' actuator/3'], [nm ' pair power/1'], 'autorouting', 'on');
    connectMuxLine(modelName, [nm ' pair power'], 34+k);
    connectMuxLine(modelName, [nm ' actuator'], 40+k, 2);
end

add_block('simulink/Sinks/Out1', [modelName '/sens'], 'Position', [1190 500 1220 520]);
add_line(modelName, 'multibody sensor mux/1', 'sens/1', 'autorouting', 'on');


% Truth bus z. The packing function emits one wide vector; the demux/reshape
% chain restores the exact TachikomaTruthBus element dimensions.
truthPack = addInterpreted(modelName, 'truth bus vector pack', 'slPackPlanarTruthVector', 113, [1210 560 1300 650]);
truthDemux = add_block('simulink/Signal Routing/Demux', [modelName '/truth element demux'], ...
    'Outputs', '[3 4 3 3 12 12 4 12 12 16 16 16]', 'Position', [1340 500 1360 720]);
truthBus = add_block('simulink/Signal Routing/Bus Creator', [modelName '/truth bus creator'], ...
    'Inputs', '12', 'OutDataTypeStr', 'Bus: TachikomaTruthBus', ...
    'UseBusObject', 'on', 'BusObject', 'TachikomaTruthBus', 'NonVirtualBus', 'on', ...
    'Position', [1560 500 1590 720]);
zOut = add_block('simulink/Sinks/Out1', [modelName '/z'], ...
    'OutDataTypeStr', 'Bus: TachikomaTruthBus', 'UseBusObject', 'on', 'BusObject', 'TachikomaTruthBus', ...
    'Position', [1660 590 1690 610]);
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
            'Position', [1420 480+20*k 1470 496+20*k]);
        add_line(modelName, src, [rname '/1'], 'autorouting', 'on');
        dst = [rname '/1'];
    end
    hTruth = add_line(modelName, dst, sprintf('truth bus creator/%d', k), 'autorouting', 'on');
    set(hTruth, 'Name', truthNames{k});
end
add_line(modelName, 'truth bus creator/1', 'z/1', 'autorouting', 'on');
annotationObj = Simulink.Annotation(modelName, sprintf([ ...
    'Planar sagittal Simscape Multibody plant. Simulation x is forward and y is upward. ', ...
    'Front/rear chains are rigidly lumped left/right pairs with doubled mass and torque. ', ...
    'Knee actuator torque uses the ideal absolute-angle coordinate. Physical joint torques are ', ...
    'hip=tauHip+tauKnee and knee=tauKnee. Hip and knee joints carry skeleton-range spring-damper ', ...
    'limits; contact friction forces are sensed for the tangent-force truth. ', ...
    'Step x=%.2f m, height=%.2f m.'], stepX, stepH));
annotationObj.Position = [140 145 780 215];
save_system(modelName, modelPath);
close_system(modelName, 0);
load_system(modelPath);
set_param(modelName, 'SimscapeLogType', 'none');
set_param(modelName, 'SimMechanicsOpenEditorOnUpdate', 'off');
save_system(modelName, modelPath);
fprintf('Planar multibody model written: %s\n', modelPath);
end

function leg = buildLeg(modelName, bodyJoint, world, lowerFloor, upperStep, prefix, hipX, elbowSign, alpha0, g, lm, contact, jointLimit, yBase)
hipXform = addTransform(modelName, [prefix ' hip anchor'], [310 yBase 370 yBase+45], [hipX, 0, 0]);
connectPhysical(modelName, bodyJoint, 'RConn', 1, hipXform, 'LConn', 1);
hipMass = addSmBlock(modelName, 'sm_lib/Body Elements/Inertia', [prefix ' hip cluster pair mass'], [410 yBase 470 yBase+45]);
set_param(hipMass, 'InertiaType', 'PointMass', 'Mass', num2str(2 * lm.hipCluster, 15));
connectPhysical(modelName, hipXform, 'RConn', 1, hipMass, 'RConn', 1);

q1 = elbowSign * alpha0;
q2 = -elbowSign * alpha0;
qrel = q2 - q1;
% The skeleton knee range applies to the internal angle |qrel| = 2*alpha.
% Front legs fold with negative qrel and rear legs with positive qrel.
if elbowSign > 0
    kneeRange = [-jointLimit.knee(2), -jointLimit.knee(1)];
else
    kneeRange = jointLimit.knee;
end
hipJoint = addRevolute(modelName, [prefix ' hip pitch joint'], [510 yBase 570 yBase+45], q1, ...
    jointLimit.hip, jointLimit);
connectPhysical(modelName, hipXform, 'RConn', 1, hipJoint, 'LConn', 1);
thighCenter = addTransform(modelName, [prefix ' thigh center offset'], [610 yBase 670 yBase+45], [0, -0.5 * g.thighLength, 0]);
connectPhysical(modelName, hipJoint, 'RConn', 1, thighCenter, 'LConn', 1);
thigh = addSmBlock(modelName, 'sm_lib/Body Elements/Brick Solid', [prefix ' thigh pair'], [710 yBase 770 yBase+45]);
set_param(thigh, 'BrickDimensions', mat2str([0.036, g.thighLength, 0.036], 15), ...
    'BasedOnType', 'Mass', 'Mass', num2str(2 * lm.thigh, 15), 'GraphicDiffuseColor', '[0.20 0.65 0.35]');
connectPhysical(modelName, thighCenter, 'RConn', 1, thigh, 'RConn', 1);

kneeAnchor = addTransform(modelName, [prefix ' knee anchor'], [610 yBase+60 670 yBase+105], [0, -g.thighLength, 0]);
connectPhysical(modelName, hipJoint, 'RConn', 1, kneeAnchor, 'LConn', 1);
kneeJoint = addRevolute(modelName, [prefix ' knee relative joint'], [710 yBase+60 770 yBase+105], qrel, ...
    kneeRange, jointLimit);
connectPhysical(modelName, kneeAnchor, 'RConn', 1, kneeJoint, 'LConn', 1);
shinCenter = addTransform(modelName, [prefix ' shin center offset'], [810 yBase+60 870 yBase+105], [0, -0.5 * g.shinLength, 0]);
connectPhysical(modelName, kneeJoint, 'RConn', 1, shinCenter, 'LConn', 1);
shin = addSmBlock(modelName, 'sm_lib/Body Elements/Brick Solid', [prefix ' shin pair'], [910 yBase+60 970 yBase+105]);
set_param(shin, 'BrickDimensions', mat2str([0.030, g.shinLength, 0.030], 15), ...
    'BasedOnType', 'Mass', 'Mass', num2str(2 * lm.shin, 15), 'GraphicDiffuseColor', '[0.15 0.55 0.30]');
connectPhysical(modelName, shinCenter, 'RConn', 1, shin, 'RConn', 1);

wheelAnchor = addTransform(modelName, [prefix ' wheel anchor'], [810 yBase+125 870 yBase+170], [0, -g.shinLength, 0]);
connectPhysical(modelName, kneeJoint, 'RConn', 1, wheelAnchor, 'LConn', 1);
wheelJoint = addRevolute(modelName, [prefix ' wheel joint'], [910 yBase+125 970 yBase+170], 0);
connectPhysical(modelName, wheelAnchor, 'RConn', 1, wheelJoint, 'LConn', 1);
wheel = addSmBlock(modelName, 'sm_lib/Body Elements/Spherical Solid', [prefix ' wheel pair'], [1010 yBase+125 1070 yBase+170]);
set_param(wheel, 'SphereRadius', num2str(g.wheelRadius, 15), 'BasedOnType', 'Mass', ...
    'Mass', num2str(2 * lm.wheelUnit, 15), 'ExportEntireGeometry', 'on', 'GraphicDiffuseColor', '[0.08 0.08 0.08]');
connectPhysical(modelName, wheelJoint, 'RConn', 1, wheel, 'RConn', 1);

lowerContact = addContact(modelName, [prefix ' lower wheel contact'], [1120 yBase+95 1190 yBase+150], contact, false);
connectPhysical(modelName, lowerFloor, 'LConn', 1, lowerContact, 'LConn', 1);
connectPhysical(modelName, wheel, 'LConn', 1, lowerContact, 'RConn', 1);
stepContact = addContact(modelName, [prefix ' step wheel contact'], [1120 yBase+170 1190 yBase+225], contact, true);
connectPhysical(modelName, upperStep, 'LConn', 1, stepContact, 'LConn', 1);
connectPhysical(modelName, wheel, 'LConn', 1, stepContact, 'RConn', 1);

footSensor = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    [prefix ' wheel center sensor'], [1120 yBase 1190 yBase+55]);
set_param(footSensor, 'MeasurementFrame', 'World', 'SenseX', 'on', 'SenseY', 'on', ...
    'SenseXDot', 'on', 'SenseYDot', 'on');
connectPhysical(modelName, world, 'RConn', 1, footSensor, 'LConn', 1);
connectPhysical(modelName, wheelJoint, 'RConn', 1, footSensor, 'RConn', 1);

leg = struct('hipJoint', hipJoint, 'kneeJoint', kneeJoint, 'wheelJoint', wheelJoint, ...
    'lowerContact', lowerContact, 'stepContact', stepContact, 'footSensor', footSensor, ...
    'initialHip', q1, 'initialKneeAbsolute', q2);
end

function blk = addSmBlock(modelName, libraryPath, name, position)
blk = add_block(libraryPath, [modelName '/' name], 'Position', position);
end

function blk = addTransform(modelName, name, position, offset)
blk = addSmBlock(modelName, ['sm_lib/Frames and' newline 'Transforms/Rigid' newline 'Transform'], name, position);
set_param(blk, 'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(offset, 15));
end

function blk = addRevolute(modelName, name, position, initialAngleRad, rangeRad, jointLimit)
blk = addSmBlock(modelName, 'sm_lib/Joints/Revolute Joint', name, position);
set_param(blk, 'PositionTargetSpecify', 'on', 'PositionTargetValue', num2str(rad2deg(initialAngleRad), 15), ...
    'TorqueActuationMode', 'InputTorque', 'MotionActuationMode', 'ComputedMotion', ...
    'SensePosition', 'on', 'SenseVelocity', 'on');
if nargin >= 6 && ~isempty(rangeRad)
    set_param(blk, ...
        'LowerLimitSpecify', 'on', 'LowerLimitBound', num2str(rangeRad(1), 15), ...
        'LowerLimitBoundUnits', 'rad', ...
        'LowerLimitStiffness', num2str(jointLimit.stiffness, 15), ...
        'LowerLimitStiffnessUnits', 'N*m/rad', ...
        'LowerLimitDamping', num2str(jointLimit.damping, 15), ...
        'LowerLimitDampingUnits', 'N*m/(rad/s)', ...
        'LowerLimitTransitionRegionWidth', num2str(jointLimit.transition, 15), ...
        'LowerLimitTransitionRegionWidthUnits', 'rad', ...
        'UpperLimitSpecify', 'on', 'UpperLimitBound', num2str(rangeRad(2), 15), ...
        'UpperLimitBoundUnits', 'rad', ...
        'UpperLimitStiffness', num2str(jointLimit.stiffness, 15), ...
        'UpperLimitStiffnessUnits', 'N*m/rad', ...
        'UpperLimitDamping', num2str(jointLimit.damping, 15), ...
        'UpperLimitDampingUnits', 'N*m/(rad/s)', ...
        'UpperLimitTransitionRegionWidth', num2str(jointLimit.transition, 15), ...
        'UpperLimitTransitionRegionWidthUnits', 'rad');
end
end

function blk = addContact(modelName, name, position, contact, isStep)
blk = addSmBlock(modelName, ['sm_lib/Forces and' newline 'Torques/Spatial' newline 'Contact Force'], name, position);
if isStep
    stiffness = 2 * contact.wallStiffness;
    damping = 2 * contact.wallDamping;
    transition = contact.wallTransitionWidth;
else
    stiffness = 2 * contact.groundStiffness;
    damping = 2 * contact.groundDamping;
    transition = contact.groundTransitionWidth;
end
set_param(blk, 'NormalForceType', 'SmoothSpringDamper', ...
    'NormalStiffness', num2str(stiffness, 15), 'NormalDamping', num2str(damping, 15), ...
    'NormalTransitionRegionWidth', num2str(transition, 15), ...
    'FrictionType', 'SmoothStickSlip', 'CoefficientOfStaticFriction', num2str(contact.muStatic, 15), ...
    'CoefficientOfDynamicFriction', num2str(contact.muDynamic, 15), ...
    'FrictionalCriticalVelocity', num2str(contact.frictionCriticalVelocity, 15), ...
    'SensingForceTorqueDirection', 'BaseOnFollower', 'SensingForceTorqueResolutionFrame', 'BaseFrame', ...
    'SenseNormalForce', 'on', 'SenseFrictionalForce', 'on');
end

function act = addActuator(modelName, name, position, variant)
blk = add_block('tachikoma_qdd_actuator_library/QDD Actuator', [modelName '/' name], 'Position', position);
if nargin >= 4 && ~isempty(variant)
    % Wheel actuators trade torque for speed: GIM6010-8 (420 rpm) raises the
    % wheel surface limit to ~1.3 m/s so the drive phase can approach the
    % commanded cruise speed.
    set_param(blk, 'LinkStatus', 'none');
    set_param([getfullname(blk) '/variant 1=A4 2=A2'], 'Value', '2');
end
act = struct('block', blk, 'name', name);
end

function ps = addPsOut(modelName, sourceBlock, rconnIndex, name, unit, position)
ph = get_param(sourceBlock, 'PortHandles');
ps = add_block('nesl_utility/PS-Simulink Converter', [modelName '/' name], 'Unit', unit, 'Position', position);
psPh = get_param(ps, 'PortHandles');
add_line(modelName, ph.RConn(rconnIndex), psPh.LConn(1), 'autorouting', 'on');
end

function connectTorque(modelName, sourceSignalBlock, jointBlock, name, position)
conv = add_block('nesl_utility/Simulink-PS Converter', [modelName '/' name], 'Unit', 'N*m', 'Position', position);
add_line(modelName, [sourceSignalBlock '/1'], [name '/1'], 'autorouting', 'on');
convPh = get_param(conv, 'PortHandles');
jointPh = get_param(jointBlock, 'PortHandles');
add_line(modelName, convPh.RConn(1), jointPh.LConn(2), 'autorouting', 'on');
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

function block = addInterpreted(modelName, name, functionName, outputWidth, position)
block = add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', [modelName '/' name], ...
    'MATLABFcn', functionName, 'OutputDimensions', num2str(outputWidth), 'SampleTime', '-1', 'Position', position);
end
