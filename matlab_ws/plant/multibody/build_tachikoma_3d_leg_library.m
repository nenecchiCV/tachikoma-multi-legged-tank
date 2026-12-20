function libraryPath = build_tachikoma_3d_leg_library(modelName, outputDir)
%BUILD_TACHIKOMA_3D_LEG_LIBRARY Build reusable front/rear 3-D leg subsystems.
%   Simulation coordinates are x-forward, y-up, z-right. Inside each leg the
%   hip universal joint is reoriented so Rx is body roll, positive Ry moves the
%   leg forward, and the knee/wheel revolute z axes are the lateral joint axis.
%   Knee torque is specified in the ideal absolute-angle coordinate. Therefore
%   the physical hip-pitch primitive receives tauHip + tauKnee while the knee
%   revolute primitive receives tauKnee.

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_3d_leg_library';
end
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(rootDir, 'plant'));
addpath(fullfile(rootDir, 'plant', 'actuator'));
addpath(fullfile(rootDir, 'plant', 'contact'));
addpath(fullfile(rootDir, 'simulink'));
if nargin < 2 || isempty(outputDir)
    outputDir = fullfile(rootDir, 'simulink', 'multibody');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

actuatorLibrary = fullfile(rootDir, 'plant', 'actuator', 'tachikoma_qdd_actuator_library.slx');
if ~isfile(actuatorLibrary)
    build_qdd_actuator_library();
end
load_system(actuatorLibrary);

libraryPath = fullfile(char(outputDir), [modelName '.slx']);
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if isfile(libraryPath)
    delete(libraryPath);
end

new_system(modelName, 'Library');
set_param(modelName, 'Lock', 'off', 'PreLoadFcn', 'tachikomaScenarioDefaults');
open_system(modelName);

skeleton = tachikomaSkeletonParams();
contact = tachikomaContactParams();
g = skeleton.geometry;
alpha0 = acos(g.legRadialNominal / (2 * g.thighLength));
jointLimit = struct( ...
    'stiffness', 5e3, 'damping', 50, 'transition', 0.05, ...
    'hipRoll', deg2rad(skeleton.joints.hipRoll.limitDeg), ...
    'hipPitch', deg2rad(skeleton.joints.hipPitch.limitDeg), ...
    'knee', deg2rad(skeleton.joints.knee.limitDeg));

frontSys = [modelName '/Tachikoma Front Leg 3D'];
add_block('built-in/Subsystem', frontSys, 'Position', [80 80 230 190]);
buildLegSubsystem(frontSys, +1, alpha0, g, skeleton.legMasses, contact, jointLimit);

rearSys = [modelName '/Tachikoma Rear Leg 3D'];
add_block('built-in/Subsystem', rearSys, 'Position', [80 240 230 350]);
buildLegSubsystem(rearSys, -1, alpha0, g, skeleton.legMasses, contact, jointLimit);

set_param(modelName, 'Lock', 'on');
save_system(modelName, libraryPath);
close_system(modelName, 0);
fprintf('3D leg library written: %s\n', libraryPath);
end

function buildLegSubsystem(sys, elbowSign, alpha0, g, lm, contact, jointLimit)
%BUILDLEGSUBSYSTEM Populate one independently actuated 3-D leg.
% Signal and physical connection interface. Physical port order on the parent
% subsystem is [base frame, lower-floor geometry, step geometry, world frame].
inNames = {'hip roll torque cmd', 'hip pitch torque cmd', 'knee torque cmd', 'wheel torque cmd'};
for k = 1:4
    add_block('simulink/Sources/In1', [sys '/' inNames{k}], ...
        'Port', num2str(k), 'Position', [30 40+45*k 70 60+45*k]);
end
cpNames = {'base frame', 'lower floor geometry', 'step geometry', 'world frame'};
for k = 1:4
    add_block('nesl_utility/Connection Port', [sys '/' cpNames{k}], ...
        'Port', num2str(k), 'Side', 'Left', 'Position', [30 260+45*k 60 285+45*k]);
end
add_block('simulink/Sinks/Out1', [sys '/leg sensor vector'], ...
    'Port', '1', 'Position', [1220 520 1260 545]);

S = [1, 0, 0; 0, 0, -1; 0, 1, 0];
C = [0, 1, 0; 0, 0, 1; 1, 0, 0];
q1 = elbowSign * alpha0;
q2 = -elbowSign * alpha0;
qrel = q2 - q1;
if elbowSign > 0
    kneeRange = [-jointLimit.knee(2), -jointLimit.knee(1)];
else
    kneeRange = jointLimit.knee;
end

hipAlign = addTransform(sys, 'hip joint frame alignment', [120 90 170 135], [0, 0, 0], S);
connectPhysical(sys, 'base frame', 'RConn', 1, hipAlign, 'LConn', 1);
hipMass = addSmBlock(sys, 'sm_lib/Body Elements/Inertia', 'hip cluster mass', [210 80 270 125]);
set_param(hipMass, 'InertiaType', 'PointMass', 'Mass', sprintf('tachikomaMassScale*%.15g', lm.hipCluster));
connectPhysical(sys, hipAlign, 'RConn', 1, hipMass, 'RConn', 1);

hipJoint = addUniversal(sys, 'hip roll pitch joint', [300 80 370 140], q1, jointLimit);
connectPhysical(sys, hipAlign, 'RConn', 1, hipJoint, 'LConn', 1);

thighCenter = addTransform(sys, 'thigh center offset', [430 70 480 110], [0, 0, 0.5 * g.thighLength]);
connectPhysical(sys, hipJoint, 'RConn', 1, thighCenter, 'LConn', 1);
thigh = addSmBlock(sys, 'sm_lib/Body Elements/Brick Solid', 'thigh link', [520 65 580 115]);
set_param(thigh, 'BrickDimensions', mat2str([0.036, 0.036, g.thighLength], 15), ...
    'BasedOnType', 'Mass', 'Mass', sprintf('tachikomaMassScale*%.15g', lm.thigh), ...
    'GraphicDiffuseColor', '[0.20 0.65 0.35]');
connectPhysical(sys, thighCenter, 'RConn', 1, thigh, 'RConn', 1);

thighEnd = addTransform(sys, 'thigh end offset', [430 140 480 180], [0, 0, g.thighLength]);
connectPhysical(sys, hipJoint, 'RConn', 1, thighEnd, 'LConn', 1);
kneeAxes = addTransform(sys, 'knee axis reorientation', [520 140 570 180], [0, 0, 0], C);
connectPhysical(sys, thighEnd, 'RConn', 1, kneeAxes, 'LConn', 1);
kneeJoint = addRevolute3D(sys, 'knee relative joint', [610 135 670 185], qrel, kneeRange, jointLimit);
connectPhysical(sys, kneeAxes, 'RConn', 1, kneeJoint, 'LConn', 1);

shinCenter = addTransform(sys, 'shin center offset', [720 125 770 165], [0.5 * g.shinLength, 0, 0]);
connectPhysical(sys, kneeJoint, 'RConn', 1, shinCenter, 'LConn', 1);
shin = addSmBlock(sys, 'sm_lib/Body Elements/Brick Solid', 'shin link', [810 120 870 170]);
set_param(shin, 'BrickDimensions', mat2str([g.shinLength, 0.030, 0.030], 15), ...
    'BasedOnType', 'Mass', 'Mass', sprintf('tachikomaMassScale*%.15g', lm.shin), ...
    'GraphicDiffuseColor', '[0.15 0.55 0.30]');
connectPhysical(sys, shinCenter, 'RConn', 1, shin, 'RConn', 1);

shinEnd = addTransform(sys, 'shin end offset', [720 195 770 235], [g.shinLength, 0, 0]);
connectPhysical(sys, kneeJoint, 'RConn', 1, shinEnd, 'LConn', 1);
wheelJoint = addRevolute3D(sys, 'wheel joint', [810 190 870 240], 0, [], jointLimit);
connectPhysical(sys, shinEnd, 'RConn', 1, wheelJoint, 'LConn', 1);
wheel = addSmBlock(sys, 'sm_lib/Body Elements/Cylindrical Solid', 'wheel unit', [910 185 970 245]);
set_param(wheel, 'CylinderRadius', num2str(g.wheelRadius, 15), ...
    'CylinderLength', num2str(g.wheelWidth, 15), ...
    'BasedOnType', 'Mass', 'Mass', sprintf('tachikomaMassScale*%.15g', lm.wheelUnit), ...
    'ExportEntireGeometry', 'on', 'GraphicDiffuseColor', '[0.08 0.08 0.08]');
connectPhysical(sys, wheelJoint, 'RConn', 1, wheel, 'RConn', 1);
% Contact geometry is a massless sphere of wheel radius, as in the planar
% model. A flat cylinder rim against a plane switches its contact point
% between the two rim edges under small wheel tilt, which makes the contact
% force discontinuous and stalls the solver once the hip-roll DOF exists.
% The cylinder above keeps the wheel inertia and appearance.
wheelContactSphere = addSmBlock(sys, 'sm_lib/Body Elements/Spherical Solid', ...
    'wheel contact sphere', [910 260 970 310]);
set_param(wheelContactSphere, 'SphereRadius', num2str(g.wheelRadius, 15), ...
    'InertiaType', 'PointMass', 'Mass', '0', ...
    'ExportEntireGeometry', 'on', 'GraphicOpacity', '0');
connectPhysical(sys, wheelJoint, 'RConn', 1, wheelContactSphere, 'RConn', 1);

lowerContact = addContact3D(sys, 'lower wheel contact', [1030 150 1100 205], contact, false);
connectPhysical(sys, 'lower floor geometry', 'RConn', 1, lowerContact, 'LConn', 1);
connectPhysical(sys, wheelContactSphere, 'LConn', 1, lowerContact, 'RConn', 1);
stepContact = addContact3D(sys, 'step wheel contact', [1030 230 1100 285], contact, true);
connectPhysical(sys, 'step geometry', 'RConn', 1, stepContact, 'LConn', 1);
connectPhysical(sys, wheelContactSphere, 'LConn', 1, stepContact, 'RConn', 1);

footPosSensor = addSmBlock(sys, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    'wheel center position sensor', [720 300 790 355]);
set_param(footPosSensor, 'MeasurementFrame', 'World', 'SenseXYZ', 'on');
connectPhysical(sys, 'world frame', 'RConn', 1, footPosSensor, 'LConn', 1);
connectPhysical(sys, wheelJoint, 'RConn', 1, footPosSensor, 'RConn', 1);
footVelSensor = addSmBlock(sys, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    'wheel center velocity sensor', [720 370 790 425]);
set_param(footVelSensor, 'MeasurementFrame', 'World', 'SenseXYZDot', 'on');
connectPhysical(sys, 'world frame', 'RConn', 1, footVelSensor, 'LConn', 1);
connectPhysical(sys, wheelJoint, 'RConn', 1, footVelSensor, 'RConn', 1);
wheelOmegaSensor = addSmBlock(sys, ['sm_lib/Frames and' newline 'Transforms/Transform' newline 'Sensor'], ...
    'wheel absolute rotation sensor', [720 440 790 495]);
set_param(wheelOmegaSensor, 'MeasurementFrame', 'World', 'SenseOmega', 'on');
connectPhysical(sys, 'world frame', 'RConn', 1, wheelOmegaSensor, 'LConn', 1);
connectPhysical(sys, wheelJoint, 'RConn', 1, wheelOmegaSensor, 'RConn', 1);

% Actuator subsystems. Wheel actuators use the selected hub-drive variant.
actRoll = addActuator3D(sys, 'hip roll actuator', [130 500 220 570]);
actPitch = addActuator3D(sys, 'hip pitch actuator', [130 590 220 660]);
actKnee = addActuator3D(sys, 'knee actuator', [130 680 220 750]);
actWheel = addActuator3D(sys, 'wheel actuator', [130 770 220 840], 'tachikomaWheelActuatorVariant');
actuators = {actRoll, actPitch, actKnee, actWheel};
for k = 1:4
    add_line(sys, sprintf('%s/1', inNames{k}), sprintf('%s/1', get_param(actuators{k}, 'Name')), 'autorouting', 'on');
end

% Joint-rate feedback and coordinate conversion for the parallel knee drive.
addPsOut(sys, hipJoint, 2, 'hip roll encoder position', 'rad', [450 500 500 525]);
addPsOut(sys, hipJoint, 3, 'hip roll encoder velocity', 'rad/s', [450 540 500 565]);
addPsOut(sys, hipJoint, 4, 'hip pitch encoder position', 'rad', [450 580 500 605]);
addPsOut(sys, hipJoint, 5, 'hip pitch encoder velocity', 'rad/s', [450 620 500 645]);
addPsOut(sys, kneeJoint, 2, 'knee relative encoder position', 'rad', [700 500 750 525]);
addPsOut(sys, kneeJoint, 3, 'knee relative encoder velocity', 'rad/s', [700 540 750 565]);
addPsOut(sys, wheelJoint, 3, 'wheel relative encoder velocity', 'rad/s', [700 580 750 605]);

add_block('simulink/Math Operations/Sum', [sys '/knee absolute speed'], 'Inputs', '++', ...
    'Position', [790 610 810 645]);
add_line(sys, 'hip pitch encoder velocity/1', 'knee absolute speed/1', 'autorouting', 'on');
add_line(sys, 'knee relative encoder velocity/1', 'knee absolute speed/2', 'autorouting', 'on');
add_block('simulink/Math Operations/Gain', [sys '/wheel actuator speed sign'], 'Gain', '-1', ...
    'Position', [790 700 820 725]);
add_line(sys, 'wheel relative encoder velocity/1', 'wheel actuator speed sign/1', 'autorouting', 'on');

add_line(sys, 'hip roll encoder velocity/1', 'hip roll actuator/2', 'autorouting', 'on');
add_line(sys, 'hip pitch encoder velocity/1', 'hip pitch actuator/2', 'autorouting', 'on');
add_line(sys, 'knee absolute speed/1', 'knee actuator/2', 'autorouting', 'on');
add_line(sys, 'wheel actuator speed sign/1', 'wheel actuator/2', 'autorouting', 'on');

% Torque actuation. Positive hip-pitch torque increases the positive-forward
% hip coordinate; knee absolute torque also appears in that coordinate.
add_block('simulink/Math Operations/Sum', [sys '/hip pitch physical torque'], 'Inputs', '++', ...
    'Position', [300 690 320 725]);
add_line(sys, 'hip pitch actuator/1', 'hip pitch physical torque/1', 'autorouting', 'on');
add_line(sys, 'knee actuator/1', 'hip pitch physical torque/2', 'autorouting', 'on');
add_block('simulink/Math Operations/Gain', [sys '/wheel physical torque sign'], 'Gain', '-1', ...
    'Position', [300 780 330 805]);
add_line(sys, 'wheel actuator/1', 'wheel physical torque sign/1', 'autorouting', 'on');

connectTorque3D(sys, 'hip roll actuator', hipJoint, 2, 'hip roll torque ps', [250 520 290 545]);
connectTorque3D(sys, 'hip pitch physical torque', hipJoint, 3, 'hip pitch torque ps', [360 690 400 715]);
connectTorque3D(sys, 'knee actuator', kneeJoint, 2, 'knee torque ps', [610 710 650 735]);
connectTorque3D(sys, 'wheel physical torque sign', wheelJoint, 2, 'wheel torque ps', [820 790 860 815]);

% Flat raw leg vector. Vector-valued sensor inputs occupy one mux port but
% expand to three elements each, giving exactly the documented 40 elements.
add_block('simulink/Signal Routing/Mux', [sys '/leg raw sensor mux'], ...
    'Inputs', '26', 'Position', [1140 500 1160 760]);
addPsOut(sys, footPosSensor, 2, 'foot position vector', 'm', [850 310 900 335]);
addPsOut(sys, footVelSensor, 2, 'foot velocity vector', 'm/s', [850 380 900 405]);
addPsOut(sys, wheelOmegaSensor, 2, 'wheel angular velocity vector', 'rad/s', [850 450 900 475]);
addPsOut(sys, lowerContact, 2, 'lower normal force vector', 'N', [1030 320 1080 345]);
addPsOut(sys, stepContact, 2, 'step normal force vector', 'N', [1030 360 1080 385]);
addPsOut(sys, lowerContact, 3, 'lower friction force vector', 'N', [1030 400 1080 425]);
addPsOut(sys, stepContact, 3, 'step friction force vector', 'N', [1030 440 1080 465]);

muxSources = { ...
    'hip roll encoder position', 'hip pitch encoder position', 'knee relative encoder position', ...
    'hip roll encoder velocity', 'hip pitch encoder velocity', 'knee relative encoder velocity', ...
    'wheel relative encoder velocity', 'foot position vector', 'foot velocity vector', ...
    'lower normal force vector', 'step normal force vector', ...
    'lower friction force vector', 'step friction force vector', 'wheel angular velocity vector'};
for k = 1:numel(muxSources)
    add_line(sys, sprintf('%s/1', muxSources{k}), sprintf('leg raw sensor mux/%d', k), 'autorouting', 'on');
end
port = numel(muxSources);
for a = 1:4
    port = port + 1;
    add_line(sys, sprintf('%s/1', get_param(actuators{a}, 'Name')), sprintf('leg raw sensor mux/%d', port), 'autorouting', 'on');
end
for a = 1:4
    port = port + 1;
    add_line(sys, sprintf('%s/2', get_param(actuators{a}, 'Name')), sprintf('leg raw sensor mux/%d', port), 'autorouting', 'on');
end
for a = 1:4
    port = port + 1;
    add_line(sys, sprintf('%s/3', get_param(actuators{a}, 'Name')), sprintf('leg raw sensor mux/%d', port), 'autorouting', 'on');
end
if port ~= 26
    error('build_tachikoma_3d_leg_library:muxWidth', 'Unexpected leg sensor mux port count.');
end
add_line(sys, 'leg raw sensor mux/1', 'leg sensor vector/1', 'autorouting', 'on');
end

function blk = addSmBlock(parent, libraryPath, name, position)
blk = add_block(libraryPath, [parent '/' name], 'Position', position);
end

function blk = addTransform(parent, name, position, offset, rotationMatrix)
blk = addSmBlock(parent, ['sm_lib/Frames and' newline 'Transforms/Rigid' newline 'Transform'], name, position);
set_param(blk, 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', mat2str(offset, 15));
if nargin >= 5 && ~isempty(rotationMatrix)
    set_param(blk, 'RotationMethod', 'RotationMatrix', ...
        'RotationMatrix', mat2str(rotationMatrix, 15));
end
end

function blk = addUniversal(parent, name, position, initialPitch, jointLimit)
blk = addSmBlock(parent, 'sm_lib/Joints/Universal Joint', name, position);
set_param(blk, ...
    'RxPositionTargetSpecify', 'on', 'RxPositionTargetValue', '0', ...
    'RxVelocityTargetSpecify', 'on', 'RxVelocityTargetValue', '0', ...
    'RyPositionTargetSpecify', 'on', 'RyPositionTargetValue', num2str(rad2deg(initialPitch), 15), ...
    'RyVelocityTargetSpecify', 'on', 'RyVelocityTargetValue', '0', ...
    'RxTorqueActuationMode', 'InputTorque', 'RxMotionActuationMode', 'ComputedMotion', ...
    'RyTorqueActuationMode', 'InputTorque', 'RyMotionActuationMode', 'ComputedMotion', ...
    'RxSensePosition', 'on', 'RxSenseVelocity', 'on', ...
    'RySensePosition', 'on', 'RySenseVelocity', 'on');
setUniversalLimit(blk, 'Rx', jointLimit.hipRoll, jointLimit);
setUniversalLimit(blk, 'Ry', jointLimit.hipPitch, jointLimit);
end

function setUniversalLimit(blk, prefix, rangeRad, jointLimit)
set_param(blk, ...
    [prefix 'LowerLimitSpecify'], 'on', [prefix 'LowerLimitBound'], num2str(rangeRad(1), 15), ...
    [prefix 'LowerLimitBoundUnits'], 'rad', ...
    [prefix 'LowerLimitStiffness'], num2str(jointLimit.stiffness, 15), ...
    [prefix 'LowerLimitStiffnessUnits'], 'N*m/rad', ...
    [prefix 'LowerLimitDamping'], num2str(jointLimit.damping, 15), ...
    [prefix 'LowerLimitDampingUnits'], 'N*m/(rad/s)', ...
    [prefix 'LowerLimitTransitionRegionWidth'], num2str(jointLimit.transition, 15), ...
    [prefix 'LowerLimitTransitionRegionWidthUnits'], 'rad', ...
    [prefix 'UpperLimitSpecify'], 'on', [prefix 'UpperLimitBound'], num2str(rangeRad(2), 15), ...
    [prefix 'UpperLimitBoundUnits'], 'rad', ...
    [prefix 'UpperLimitStiffness'], num2str(jointLimit.stiffness, 15), ...
    [prefix 'UpperLimitStiffnessUnits'], 'N*m/rad', ...
    [prefix 'UpperLimitDamping'], num2str(jointLimit.damping, 15), ...
    [prefix 'UpperLimitDampingUnits'], 'N*m/(rad/s)', ...
    [prefix 'UpperLimitTransitionRegionWidth'], num2str(jointLimit.transition, 15), ...
    [prefix 'UpperLimitTransitionRegionWidthUnits'], 'rad');
end

function blk = addRevolute3D(parent, name, position, initialAngleRad, rangeRad, jointLimit)
blk = addSmBlock(parent, 'sm_lib/Joints/Revolute Joint', name, position);
set_param(blk, 'PositionTargetSpecify', 'on', 'PositionTargetValue', num2str(rad2deg(initialAngleRad), 15), ...
    'VelocityTargetSpecify', 'on', 'VelocityTargetValue', '0', ...
    'TorqueActuationMode', 'InputTorque', 'MotionActuationMode', 'ComputedMotion', ...
    'SensePosition', 'on', 'SenseVelocity', 'on');
if ~isempty(rangeRad)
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

function blk = addContact3D(parent, name, position, contact, isStep)
blk = addSmBlock(parent, ['sm_lib/Forces and' newline 'Torques/Spatial' newline 'Contact Force'], name, position);
if isStep
    stiffness = contact.wallStiffness;
    damping = contact.wallDamping;
    transition = contact.wallTransitionWidth;
else
    stiffness = contact.groundStiffness;
    damping = contact.groundDamping;
    transition = contact.groundTransitionWidth;
end
set_param(blk, 'NormalForceType', 'SmoothSpringDamper', ...
    'NormalStiffness', num2str(stiffness, 15), 'NormalDamping', num2str(damping, 15), ...
    'NormalTransitionRegionWidth', num2str(transition, 15), ...
    'FrictionType', 'SmoothStickSlip', 'CoefficientOfStaticFriction', 'tachikomaContactMuStatic', ...
    'CoefficientOfDynamicFriction', 'tachikomaContactMuDynamic', ...
    'FrictionalCriticalVelocity', num2str(contact.frictionCriticalVelocity, 15), ...
    'SensingForceTorqueDirection', 'BaseOnFollower', 'SensingForceTorqueResolutionFrame', 'BaseFrame', ...
    'SenseNormalForce', 'on', 'SenseFrictionalForce', 'on');
end

function blk = addActuator3D(parent, name, position, variantExpression)
blk = add_block('tachikoma_qdd_actuator_library/QDD Actuator', [parent '/' name], 'Position', position);
if nargin >= 4 && ~isempty(variantExpression)
    set_param(blk, 'LinkStatus', 'none');
    set_param([getfullname(blk) '/variant 1=A4 2=A2 3=GM 4=RM'], 'Value', variantExpression);
end
end

function ps = addPsOut(parent, sourceBlock, rconnIndex, name, unit, position)
ph = get_param(sourceBlock, 'PortHandles');
ps = add_block('nesl_utility/PS-Simulink Converter', [parent '/' name], 'Unit', unit, 'Position', position);
psPh = get_param(ps, 'PortHandles');
add_line(parent, ph.RConn(rconnIndex), psPh.LConn(1), 'autorouting', 'on');
end

function connectTorque3D(parent, sourceSignalBlock, jointBlock, jointPort, name, position)
conv = add_block('nesl_utility/Simulink-PS Converter', [parent '/' name], 'Unit', 'N*m', 'Position', position);
add_line(parent, [sourceSignalBlock '/1'], [name '/1'], 'autorouting', 'on');
convPh = get_param(conv, 'PortHandles');
jointPh = get_param(jointBlock, 'PortHandles');
add_line(parent, convPh.RConn(1), jointPh.LConn(jointPort), 'autorouting', 'on');
end

function connectPhysical(parent, blockA, portTypeA, indexA, blockB, portTypeB, indexB)
if ischar(blockA) || isstring(blockA)
    if ~contains(char(blockA), '/')
        blockA = [parent '/' char(blockA)];
    end
end
if ischar(blockB) || isstring(blockB)
    if ~contains(char(blockB), '/')
        blockB = [parent '/' char(blockB)];
    end
end
phA = get_param(blockA, 'PortHandles');
phB = get_param(blockB, 'PortHandles');
add_line(parent, phA.(portTypeA)(indexA), phB.(portTypeB)(indexB), 'autorouting', 'on');
end
