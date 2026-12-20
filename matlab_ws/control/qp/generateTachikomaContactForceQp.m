function problem = generateTachikomaContactForceQp(seed, caseIndex, options)
%GENERATETACHIKOMACONTACTFORCEQP Build one deterministic 12-variable force QP.
%   Decision variables are [fx fy fz] for FL/FR/RL/RR feet. Equality
%   constraints impose the desired six-dimensional body wrench. Inequality
%   constraints impose nonnegative normal force, a linearized friction cone,
%   an actuator-limited maximum normal force, and the continuous wheel-lock
%   force limit in the rolling direction.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(caseIndex), caseIndex = 1; end
if nargin < 3 || isempty(options), options = struct(); end
rng(seed + 1000 * caseIndex, 'twister');
mass = 8.0;
gravity = 9.81;
mu = 0.7;
maxNormalForce = 180.0;
wheelActuator = qddActuatorParams('RepeatMax24-27Hub');
wheelRadius = tachikomaSkeletonParams().geometry.wheelRadius;
maxRollingForce = wheelActuator.continuousTorque / wheelRadius;
if isfield(options, 'maxRollingForce') && ~isempty(options.maxRollingForce)
    maxRollingForce = options.maxRollingForce;
end
contactX = [0.34; 0.34; -0.34; -0.34] + 0.015 * randn(4, 1);
contactY = [0.18; -0.18; 0.18; -0.18] + 0.010 * randn(4, 1);
contactZ = 0.02 * randn(4, 1);
contact = [contactX(:).'; contactY(:).'; contactZ(:).'];

Aeq = zeros(6, 12);
for leg = 1:4
    cols = 3 * leg - 2:3 * leg;
    Aeq(1:3, cols) = eye(3);
    r = contact(:, leg);
    Aeq(4:6, cols) = [0, -r(3), r(2); r(3), 0, -r(1); -r(2), r(1), 0];
end
beq = [30.0 + 8.0 * rand() + 5.0 * randn(); 6.0 * randn(); mass * gravity + 5.0 * randn(); ...
    3.0 * randn(); 3.0 * randn(); 1.5 * randn()];

H = eye(12);
nominalNormal = mass * gravity / 4;
f = zeros(12, 1);
f(3:3:end) = -nominalNormal;

nLegConstraints = 8;
A = zeros(4 * nLegConstraints, 12);
b = zeros(4 * nLegConstraints, 1);
row = 0;
for leg = 1:4
    c = 3 * leg - 2:3 * leg;
    rows = row + (1:nLegConstraints);
    A(rows(1), c) = [1, 0, -mu];
    A(rows(2), c) = [-1, 0, -mu];
    A(rows(3), c) = [0, 1, -mu];
    A(rows(4), c) = [0, -1, -mu];
    A(rows(5), c(3)) = -1;
    A(rows(6), c(3)) = 1;
    b(rows(6)) = maxNormalForce;
    A(rows(7), c) = [1, 0, 0];
    b(rows(7)) = maxRollingForce;
    A(rows(8), c) = [-1, 0, 0];
    b(rows(8)) = maxRollingForce;
    row = row + nLegConstraints;
end

problem = struct();
problem.H = H;
problem.f = f;
problem.A = A;
problem.b = b;
problem.Aeq = Aeq;
problem.beq = beq;
problem.iA0 = false(size(A, 1), 1);
problem.mu = mu;
problem.maxNormalForce = maxNormalForce;
problem.maxRollingForce = maxRollingForce;
problem.contact = contact;
problem.seed = seed;
problem.caseIndex = caseIndex;
end
