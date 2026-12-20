function skeleton = tachikomaSkeletonParams(wheelDrive)
%TACHIKOMASKELETONPARAMS Authoritative skeleton dimensions and mass properties.
%   Dimensions, rigid-body masses, inertia tensors, joint ranges, and planar
%   reduced-model equivalents are the single source for Tachikoma plant models.
%   WHEELDRIVE is "all" (default) or "rear".

if nargin < 1 || isempty(wheelDrive)
    wheelDrive = "all";
end

skeleton = struct();
skeleton.meta = struct( ...
    'name', "tachikoma-skeleton-stage1", ...
    'version', "2026-12-08", ...
    'scaleClass', "40 cm class", ...
    'source', "docs/plan/02 case A and docs/plan/03 mass budget A-4");

% Body x points forward, y points left, and z points up.
g = struct();
g.bodyLength = 0.36;
g.bodyWidth = 0.28;
g.bodyHeight = 0.16;
g.machineHeightNominal = 0.40;
g.machineHeightMin = 0.40;
g.machineHeightMax = 0.50;
g.thighLength = 0.20;
g.shinLength = 0.20;
g.legLinkTotal = g.thighLength + g.shinLength;
g.legRadialMin = 0.215; % m, rounded from 2*0.20*cos(115 deg/2) = 0.21492 m
g.legRadialNominal = 0.31;
g.legRadialMax = 0.39;
g.wheelRadius = 0.03;
g.wheelDiameter = 2 * g.wheelRadius;
g.wheelWidth = 0.035;
g.hipX = 0.18;
g.hipY = 0.13;
g.hipZ = 0.0;
g.hipPositions = [ ...
     g.hipX,  g.hipY, g.hipZ; ...
     g.hipX, -g.hipY, g.hipZ; ...
    -g.hipX,  g.hipY, g.hipZ; ...
    -g.hipX, -g.hipY, g.hipZ];
g.legNames = ["frontLeft", "frontRight", "rearLeft", "rearRight"];
g.frontPairLegs = [1, 2];
g.rearPairLegs = [3, 4];
skeleton.geometry = g;

% The first hip axis is roll about body x (RV-03). Knee actuation is the
% first ideal parallel-drive model using knee absolute-angle actuation (RV-04).
j = struct();
j.legJointOrder = ["hipRoll", "hipPitch", "knee"];
j.hipRoll = struct('axis', [1, 0, 0], 'limitDeg', [-45, 45], ...
    'description', "first hip axis, body-x roll");
j.hipPitch = struct('axis', [0, 1, 0], 'limitDeg', [-75, 45], ...
    'description', "second hip axis, sagittal pitch, 120 deg travel");
j.knee = struct('axis', [0, 1, 0], 'limitDeg', [25, 115], ...
    'drive', "ideal parallel linkage, knee absolute-angle actuation", ...
    'description', "coaxial hip actuator drives the knee absolute angle");
j.wheel = struct('axis', [0, 1, 0], 'limitDeg', [-Inf, Inf], ...
    'description', "continuous wheel rotation");
skeleton.joints = j;

switch lower(string(wheelDrive))
    case "all"
        drivenMask = true(4, 1);
    case "rear"
        drivenMask = [false; false; true; true];
    otherwise
        error('tachikomaSkeletonParams:unknownWheelDrive', ...
            'wheelDrive must be "all" or "rear".');
end
skeleton.wheels = struct( ...
    'driveConfiguration', string(wheelDrive), ...
    'drivenMask', drivenMask, ...
    'count', nnz(drivenMask), ...
    'radius', g.wheelRadius, ...
    'width', g.wheelWidth);

m = struct();
m.exteriorShell = 0.80;
m.fullMassTarget = 7.92;
m.frameMassTarget = m.fullMassTarget - m.exteriorShell;
m.actuatorMassTotal = 4.50;
skeleton.massBudget = m;

legMasses = struct('hipCluster', 1.125, 'thigh', 0.11, ...
    'shin', 0.09, 'wheelUnit', 0.085);
bodyMasses = struct('torsoAssembly', 1.50);

rNom = g.legRadialNominal;
alphaNom = acos(rNom / (2 * g.thighLength));
kneeOutward = 0.5 * g.thighLength * sin(alphaNom);
bodyDefs = cell(17, 1);
bodyIndex = 0;

bodyIndex = bodyIndex + 1;
bodyDefs{bodyIndex} = makeBody("torsoAssembly", bodyMasses.torsoAssembly, [0, 0, 0], ...
    boxInertia(bodyMasses.torsoAssembly, g.bodyLength, g.bodyWidth, g.bodyHeight), ...
    "0.36 x 0.28 x 0.16 m rectangular torso assembly");

for leg = 1:4
    hip = g.hipPositions(leg, :);
    xSign = sign(hip(1));
    segmentX = hip(1) + xSign * kneeOutward;

    bodyIndex = bodyIndex + 1;
    bodyDefs{bodyIndex} = makeBody("hipCluster" + g.legNames(leg), legMasses.hipCluster, hip, ...
        boxInertia(legMasses.hipCluster, 0.13, 0.12, 0.11), ...
        "three coaxial QDD actuators as a rectangular cluster");

    thighAxis = [xSign * sin(alphaNom), 0, -cos(alphaNom)];
    thighCom = [segmentX, hip(2), hip(3) - 0.25 * rNom];
    bodyIndex = bodyIndex + 1;
    bodyDefs{bodyIndex} = makeBody("thigh" + g.legNames(leg), legMasses.thigh, thighCom, ...
        rodInertia(legMasses.thigh, g.thighLength, 0.018, thighAxis), ...
        "0.20 m slender carbon link");

    shinAxis = [-xSign * sin(alphaNom), 0, -cos(alphaNom)];
    shinCom = [segmentX, hip(2), hip(3) - 0.75 * rNom];
    bodyIndex = bodyIndex + 1;
    bodyDefs{bodyIndex} = makeBody("shin" + g.legNames(leg), legMasses.shin, shinCom, ...
        rodInertia(legMasses.shin, g.shinLength, 0.015, shinAxis), ...
        "0.20 m slender carbon link");

    wheelCom = [hip(1), hip(2), hip(3) - rNom];
    bodyIndex = bodyIndex + 1;
    bodyDefs{bodyIndex} = makeBody("wheelUnit" + g.legNames(leg), legMasses.wheelUnit, wheelCom, ...
        cylinderInertiaY(legMasses.wheelUnit, g.wheelRadius, g.wheelWidth), ...
        "60 mm cylindrical wheel unit with a 24 mm-class planetary hub drive");
end

bodies = vertcat(bodyDefs{:});
skeleton.bodies = bodies;
skeleton.legMasses = legMasses;
skeleton.bodyMasses = bodyMasses;
skeleton.massFrame = sum([bodies.mass]);
skeleton.massTotalWithShell = skeleton.massFrame + m.exteriorShell;
skeleton.actuatorMassRatioFrame = m.actuatorMassTotal / skeleton.massFrame;
skeleton.actuatorMassRatioFull = m.actuatorMassTotal / skeleton.massTotalWithShell;
skeleton.planar = derivePlanarSkeletonEquivalent(skeleton);
end

function body = makeBody(name, mass, com, inertia, shape)
body = struct('name', name, 'mass', mass, 'com', com, ...
    'inertia', inertia, 'shape', shape);
end

function I = boxInertia(mass, lx, ly, lz)
I = mass / 12 * [ly^2 + lz^2, 0, 0; ...
    0, lx^2 + lz^2, 0; ...
    0, 0, lx^2 + ly^2];
end

function I = rodInertia(mass, len, radius, axisVector)
axisVector = axisVector(:) / norm(axisVector);
iAxial = 0.5 * mass * radius^2;
iPerpendicular = mass * (3 * radius^2 + len^2) / 12;
axisProjector = axisVector * axisVector.';
I = iAxial * axisProjector + iPerpendicular * (eye(3) - axisProjector);
end

function I = cylinderInertiaY(mass, radius, width)
iRadial = mass * (3 * radius^2 + width^2) / 12;
iAxial = 0.5 * mass * radius^2;
I = [iRadial, 0, 0; 0, iAxial, 0; 0, 0, iRadial];
end

function planar = derivePlanarSkeletonEquivalent(skeleton)
g = skeleton.geometry;
lm = skeleton.legMasses;
r = g.legRadialNominal;
alpha = acos(r / (2 * g.thighLength));
dxdr = -cos(alpha) / (4 * sin(alpha));

thighSpeedFactor = dxdr^2 + 0.25^2;
shinSpeedFactor = dxdr^2 + 0.75^2;
movingMassPerLeg = lm.thigh * thighSpeedFactor + ...
    lm.shin * shinSpeedFactor + lm.wheelUnit;
footPairMass = 2 * movingMassPerLeg;

inertiaPitch = 0.0;
for k = 1:numel(skeleton.bodies)
    body = skeleton.bodies(k);
    inertiaPitch = inertiaPitch + body.inertia(2, 2) + body.mass * body.com(1)^2;
end

planar = struct();
planar.legMin = g.legRadialMin;
planar.legNom = g.legRadialNominal;
planar.legMax = g.legRadialMax;
planar.hipX = g.hipX;
planar.hipZ = g.hipZ;
planar.footRadius = g.wheelRadius;
planar.mFrame = skeleton.massFrame;
planar.mFootPair = footPairMass;
planar.mBody = skeleton.massFrame - 2 * footPairMass;
planar.inertiaPitch = inertiaPitch;
planar.effectiveMassDerivation = ...
    "mFootPair is the two-leg kinetic-energy equivalent mass for radial " + ...
    "extension at legNom. mBody is frame mass minus the front and rear " + ...
    "effective pairs. inertiaPitch is the nominal rigid-body pitch inertia.";
end
