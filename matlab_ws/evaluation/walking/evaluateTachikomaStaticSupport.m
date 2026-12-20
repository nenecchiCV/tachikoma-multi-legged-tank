function support = evaluateTachikomaStaticSupport(bodyHeight, rollDeg, pitchDeg, comXY, options)
%EVALUATETACHIKOMASTATICSUPPORT Evaluate one four-stance static support state.
%   COMXY is the horizontal translation of the body-center/COM projection
%   relative to the nominal four-contact formation on flat ground. Foot
%   positions remain at the nominal hip x/y locations. Joint-limit feasibility
%   and continuous actuator torque feasibility are both required.

arguments
    bodyHeight (1, 1) double
    rollDeg (1, 1) double
    pitchDeg (1, 1) double
    comXY (1, 2) double
    options.skeleton struct = tachikomaSkeletonParams()
    options.torqueLimit (1, 1) double = NaN
    options.normalForceMinimum (1, 1) double = 0.0
    options.contactXY double = []
end

skeleton = options.skeleton;
if isempty(options.contactXY)
    contactXY = skeleton.geometry.hipPositions(:, 1:2);
else
    contactXY = options.contactXY;
end
if ~isequal(size(contactXY), [4, 2])
    error('evaluateTachikomaStaticSupport:invalidContactXY', ...
        'contactXY must be a 4x2 matrix.');
end
if isnan(options.torqueLimit)
    actuator = qddActuatorParams('GIM8108-8');
    torqueLimit = actuator.continuousTorque;
else
    torqueLimit = options.torqueLimit;
end

g = skeleton.geometry;
elbowSigns = [1.0; 1.0; -1.0; -1.0];
euler = [deg2rad(rollDeg); deg2rad(pitchDeg); 0.0];
R = eulerToRotationMatrix3D(euler);
bodyCenterWorld = [comXY(1); comXY(2); bodyHeight];
jointPosition = zeros(4, 3);
withinIk = true(4, 1);
footWorld = zeros(4, 3);
footBody = zeros(4, 3);
ikDiagnostics = cell(4, 1);
for leg = 1:4
    hipBody = g.hipPositions(leg, :).';
    hipWorld = bodyCenterWorld + R * hipBody;
    footWorld(leg, :) = [contactXY(leg, 1:2), 0.0];
    wheelCenterWorld = [contactXY(leg, 1); contactXY(leg, 2); g.wheelRadius];
    footVectorWorld = wheelCenterWorld - hipWorld;
    footBody(leg, :) = (R.' * footVectorWorld).';
    [withinIk(leg), jointPosition(leg, :), ikDiagnostics{leg}] = ...
        tachikomaFootIkWithinLimits(footBody(leg, :), elbowSigns(leg), skeleton);
end

support = struct();
support.withinJointLimits = all(withinIk);
support.jointPosition = jointPosition;
support.footBody = footBody;
support.footWorld = footWorld;
support.ikDiagnostics = ikDiagnostics;
support.torqueLimit = torqueLimit;
support.feasible = false;
support.normalForces = zeros(4, 1);
support.jointTorque = zeros(4, 3);
support.maxAbsTorque = Inf;
support.exitflag = NaN;
if ~support.withinJointLimits
    return;
end

mass = skeleton.massTotalWithShell;
weight = mass * 9.81;
legKinematics = jointToLeg3D(jointPosition, zeros(4, 3), g.thighLength);
torqueMap = zeros(12, 4);
for leg = 1:4
    unitReactionWorld = [0.0; 0.0; 1.0];
    reactionBody = R.' * unitReactionWorld;
    torqueColumn = legKinematics.jacobian(:, :, leg).' * reactionBody;
    torqueMap((3 * leg - 2):(3 * leg), leg) = torqueColumn;
end

% Ground reactions are upward. With r as the contact position relative to the
% COM projection, r x [0 0 N]' gives moments [y*N, -x*N, 0].
relativeXY = footWorld(:, 1:2) - reshape(comXY, 1, 2);
Aeq = zeros(3, 4);
Aeq(1, :) = 1.0;
Aeq(2, :) = relativeXY(:, 2).';
Aeq(3, :) = -relativeXY(:, 1).';
beq = [weight; 0.0; 0.0];
H = eye(4);
f = -0.25 * weight * ones(4, 1);
Aineq = [torqueMap; -torqueMap];
bineq = torqueLimit * ones(24, 1);
lb = options.normalForceMinimum * ones(4, 1);
ub = weight * ones(4, 1);
qpOptions = optimoptions('quadprog', 'Display', 'off');
[normalForces, ~, exitflag] = quadprog(H, f, Aineq, bineq, Aeq, beq, lb, ub, [], qpOptions);
support.exitflag = exitflag;
if exitflag <= 0 || isempty(normalForces)
    return;
end

if norm(Aeq * normalForces - beq, inf) > 1e-7
    return;
end
support.normalForces = normalForces;
torqueVector = torqueMap * normalForces;
support.jointTorque = reshape(torqueVector, 3, 4).';
support.maxAbsTorque = max(abs(torqueVector));
support.feasible = support.maxAbsTorque <= torqueLimit + 1e-8;
end
