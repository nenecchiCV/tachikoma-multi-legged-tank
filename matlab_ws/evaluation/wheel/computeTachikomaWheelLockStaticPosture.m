function result = computeTachikomaWheelLockStaticPosture(bodyHeight, rollDeg, pitchDeg, options)
%COMPUTETACHIKOMAWHEELLOCKSTATICPOSTURE Solve a four-contact static force allocation.
%   This is a rigid-body equilibrium screen for four grounded wheel contacts.
%   The contacts use the nominal hip x/y rectangle. A posture-dependent CoM
%   projection offset BODYHEIGHT*sin(angle) is applied as a conservative
%   first-pass bound for mass-distribution shift. Decision variables are
%   world-frame ground forces [fx fy fz] at each wheel. The solution enforces
%   force/moment balance, nonnegative normal force, a linearized static
%   friction cone, and the continuous rolling-force limit.

arguments
    bodyHeight (1, 1) double = 0.34
    rollDeg (1, 1) double = 0.0
    pitchDeg (1, 1) double = 0.0
    options.mass (1, 1) double = tachikomaSkeletonParams().massBudget.fullMassTarget
    options.gravity (1, 1) double = 9.80665
    options.maxRollingForce (1, 1) double = tachikomaWheelLockParams().rollingContinuousForce
end

skeleton = tachikomaSkeletonParams();
contact = tachikomaContactParams();
mu = contact.muStatic;
x = [skeleton.geometry.hipX; skeleton.geometry.hipX; -skeleton.geometry.hipX; -skeleton.geometry.hipX];
y = [skeleton.geometry.hipY; -skeleton.geometry.hipY; skeleton.geometry.hipY; -skeleton.geometry.hipY];
comX = bodyHeight * sind(pitchDeg);
comY = bodyHeight * sind(rollDeg);

Aeq = zeros(6, 12);
beq = [0.0; 0.0; options.mass * options.gravity; 0.0; 0.0; 0.0];
for leg = 1:4
    cols = 3 * leg - 2:3 * leg;
    Aeq(1:3, cols) = eye(3);
    r = [x(leg) - comX; y(leg) - comY; -bodyHeight];
    Aeq(4:6, cols) = [0.0, -r(3), r(2); r(3), 0.0, -r(1); -r(2), r(1), 0.0];
end

nLegConstraints = 8;
A = zeros(4 * nLegConstraints, 12);
b = zeros(4 * nLegConstraints, 1);
row = 0;
for leg = 1:4
    cols = 3 * leg - 2:3 * leg;
    rows = row + (1:nLegConstraints);
    A(rows(1), cols) = [1.0, 0.0, -mu];
    A(rows(2), cols) = [-1.0, 0.0, -mu];
    A(rows(3), cols) = [0.0, 1.0, -mu];
    A(rows(4), cols) = [0.0, -1.0, -mu];
    A(rows(5), cols(3)) = -1.0;
    A(rows(6), cols) = [1.0, 0.0, 0.0];
    b(rows(6)) = options.maxRollingForce;
    A(rows(7), cols) = [-1.0, 0.0, 0.0];
    b(rows(7)) = options.maxRollingForce;
    A(rows(8), cols(3)) = 1.0;
    b(rows(8)) = 180.0;
    row = row + nLegConstraints;
end

% Minimum-norm force allocation is the least-reliance screen for wheel lock:
% if a solution with small or zero rolling force exists, powered locking does
% not need to depend on larger tangential forces for this static posture.
H = eye(12);
f = zeros(12, 1);
[force, exitflag] = tachikomaActiveSetQP(H, f, A, b, Aeq, beq, false(size(A, 1), 1));

result = struct();
result.bodyHeight = bodyHeight;
result.rollDeg = rollDeg;
result.pitchDeg = pitchDeg;
result.comOffset = [comX, comY];
result.force = reshape(force, 3, 4).';
result.rollingForce = force(1:3:end);
result.normalForce = force(3:3:end);
result.maxAbsRollingForce = max(abs(result.rollingForce));
result.maxAbsLateralForce = max(abs(force(2:3:end)));
result.equalityResidual = max(abs(Aeq * force - beq));
result.inequalityMax = max(A * force - b);
result.exitflag = exitflag;
result.feasible = exitflag > 0 && result.equalityResidual < 1e-8 && result.inequalityMax < 1e-8;
result.muStatic = mu;
result.maxRollingForce = options.maxRollingForce;
end
