function shape = computeTachikomaVehicleShape(verticalLegLength, frontForwardOffset, rearBackwardOffset, outwardRollDeg, options)
%COMPUTETACHIKOMAVEHICLESHAPE Evaluate one flat-ground driving vehicle shape.
%   The shape is parameterized by the sagittal downward leg length D, the
%   front foot forward offset XF, the rear foot backward offset XR, and the
%   outward hip-roll magnitude PHI. Front foot x relative to its hip is XF;
%   rear foot x is -XR. Positive PHI moves the left feet toward body-left and
%   the right feet toward body-right. The resulting wheel-center positions
%   relative to each hip are [XF, +/-D*sin(PHI), -D*cos(PHI)] and
%   [-XR, +/-D*sin(PHI), -D*cos(PHI)]. All positions use the public robot
%   frame: x forward, y left, z up.

arguments
    verticalLegLength (1, 1) double = 0.31
    frontForwardOffset (1, 1) double = 0.0
    rearBackwardOffset (1, 1) double = 0.0
    outwardRollDeg (1, 1) double = 0.0
    options.skeleton struct = tachikomaSkeletonParams()
    options.includeShell (1, 1) logical = true
end

skeleton = options.skeleton;
g = skeleton.geometry;
roll = deg2rad(outwardRollDeg);
lateral = verticalLegLength * sin(roll);
down = verticalLegLength * cos(roll);
bodyHeight = down + g.wheelRadius;
wheelbase = 2 * g.hipX + frontForwardOffset + rearBackwardOffset;
track = 2 * g.hipY + 2 * lateral;

legNames = ["frontLeft", "frontRight", "rearLeft", "rearRight"];
elbowSigns = [1.0, 1.0, -1.0, -1.0];
sideSigns = [1.0, -1.0, 1.0, -1.0];
xRelative = [frontForwardOffset, frontForwardOffset, -rearBackwardOffset, -rearBackwardOffset];
contactXY = zeros(4, 2);
contactXYZ = zeros(4, 3);
jointPosition = zeros(4, 3);
ikWithin = false(4, 1);
ikDiagnostics = cell(4, 1);
radialLength = zeros(4, 1);
for leg = 1:4
    hip = g.hipPositions(leg, :);
    footRelative = [xRelative(leg), sideSigns(leg) * lateral, -down];
    contactXYZ(leg, :) = hip + footRelative + [0.0, 0.0, bodyHeight];
    contactXY(leg, :) = contactXYZ(leg, 1:2);
    [ikWithin(leg), jointPosition(leg, :), ikDiagnostics{leg}] = tachikomaFootIkWithinLimits( ...
        footRelative, elbowSigns(leg), skeleton);
    radialLength(leg) = norm(footRelative);
end

lm = skeleton.legMasses;
fixedMasses = [1.50; repmat(lm.hipCluster, 4, 1)];
fixedPositions = [0.0, 0.0, 0.0; g.hipPositions];
fixedInertiaZ = [boxInertiaZ(1.50, g.bodyLength, g.bodyWidth); ...
    repmat(boxInertiaZ(lm.hipCluster, 0.13, 0.12), 4, 1)];
if options.includeShell
    shellMass = skeleton.massBudget.exteriorShell;
    fixedMasses(1) = fixedMasses(1) + shellMass;
    fixedInertiaZ(1) = fixedInertiaZ(1) + boxInertiaZ(shellMass, g.bodyLength, g.bodyWidth);
end
masses = fixedMasses(:);
positions = fixedPositions;
inertiaZ = fixedInertiaZ(:);
movingMasses = [lm.thigh; lm.shin; lm.wheelUnit];
movingFractions = [0.25; 0.75; 1.0];
for leg = 1:4
    hip = g.hipPositions(leg, :);
    footBody = hip + [xRelative(leg), sideSigns(leg) * lateral, -down];
    for im = 1:numel(movingMasses)
        fraction = movingFractions(im);
        positions(end + 1, :) = hip + fraction * (footBody - hip); %#ok<AGROW>
        masses(end + 1, 1) = movingMasses(im); %#ok<AGROW>
        inertiaZ(end + 1, 1) = 0.0; %#ok<AGROW>
    end
end
totalMass = sum(masses);
comRelative = sum(positions .* masses, 1) / totalMass;
comHeight = bodyHeight + comRelative(3);
comXY = comRelative(1:2);
rawInertiaZ = sum(inertiaZ + masses .* (positions(:, 1).^2 + positions(:, 2).^2));
yawInertia = rawInertiaZ - totalMass * sum(comXY.^2);

frontIndices = [1, 2];
rearIndices = [3, 4];
weight = totalMass * 9.81;
xFront = mean(contactXY(frontIndices, 1));
xRear = mean(contactXY(rearIndices, 1));
span = max(xFront - xRear, 1e-9);
frontShare = min(max((comXY(1) - xRear) / span, 0.0), 1.0);
normalPerWheel = zeros(4, 1);
normalPerWheel(frontIndices) = 0.5 * frontShare * weight;
normalPerWheel(rearIndices) = 0.5 * (1.0 - frontShare) * weight;

shape = struct();
shape.parameters = struct('verticalLegLength', verticalLegLength, ...
    'frontForwardOffset', frontForwardOffset, ...
    'rearBackwardOffset', rearBackwardOffset, ...
    'outwardRollDeg', outwardRollDeg);
shape.contactXY = contactXY;
shape.contactXYZ = contactXYZ;
shape.jointPosition = jointPosition;
shape.ikWithin = ikWithin;
shape.ikDiagnostics = ikDiagnostics;
shape.radialLength = radialLength;
shape.wheelbase = wheelbase;
shape.track = track;
shape.bodyHeight = bodyHeight;
shape.comHeight = comHeight;
shape.comXY = comXY;
shape.totalMass = totalMass;
shape.yawInertia = yawInertia;
shape.normalPerWheel = normalPerWheel;
shape.frontNormalShare = frontShare;
shape.sagittalDownLength = down;
shape.lateralFootOffset = lateral;
shape.kinematicallyFeasible = all(ikWithin) && wheelbase >= 0.18 && ...
    all(radialLength <= g.legRadialMax + 1e-12) && ...
    all(radialLength >= g.legRadialMin - 1e-12);
shape.legNames = legNames;
shape.massPositionsRelative = positions;
shape.massValues = masses;
end

function izz = boxInertiaZ(mass, lx, ly)
izz = mass * (lx^2 + ly^2) / 12.0;
end
