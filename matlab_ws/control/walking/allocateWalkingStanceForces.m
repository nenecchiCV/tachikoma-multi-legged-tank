function [forces, info] = allocateWalkingStanceForces(contactsWorld, desiredWrench, bodyPosition, yaw, options)
%ALLOCATEWALKINGSTANCEFORCES Distribute a body wrench over the stance feet.
%   CONTACTSWORLD rows are the world-frame contact positions of the active
%   stance feet (3 or 4 rows). DESIREDWRENCH is [Fx Fy Fz Mx My Mz] at the
%   body position, expressed in the gravity-aligned frame at heading YAW so
%   that the x axis is the wheel rolling direction. The quadratic program
%   tracks the wrench in least squares with a small force regularization,
%   subject to the linearized friction pyramid, nonnegative and limited
%   normal force, and the continuous wheel rolling-force limit of issue #45.
%   Forces are the ground reaction forces acting ON the feet (positive fz
%   upward), expressed in the same yaw-aligned gravity frame as the wrench.
%   The active set is warm-started across calls at the 500 Hz force rate
%   through INFO.activeSetIn/Out.

arguments
    contactsWorld double
    desiredWrench (6, 1) double
    bodyPosition (3, 1) double
    yaw (1, 1) double
    options.mu (1, 1) double = 0.7
    options.maxNormalForce (1, 1) double = 180.0
    options.maxRollingForce (1, 1) double = 20.0
    options.wrenchWeights (6, 1) double = [30.0; 30.0; 30.0; 12.0; 12.0; 6.0]
    options.forceRegularization (1, 1) double = 1e-2
    options.nominalNormalForce (1, 1) double = 8.0 * 9.81 / 4
    options.activeSetIn logical = []
end

nContact = size(contactsWorld, 1);
nVar = 3 * nContact;
if nContact < 1
    forces = zeros(0, 3);
    info = struct('exitflag', 0, 'activeSetOut', false(0, 1), 'wrenchError', zeros(6, 1));
    return;
end

cy = cos(yaw);
sy = sin(yaw);
% Everything below is expressed in the yaw-aligned gravity frame: the world
% frame rotated by -yaw about z, so the x axis is the wheel rolling direction
% and the friction pyramid stays axis-aligned. Forces are returned in the
% same frame.
rotW = [cy, -sy, 0.0; sy, cy, 0.0; 0.0, 0.0, 1.0];
contactsYaw = (rotW.' * contactsWorld.').';
bodyYaw = rotW.' * bodyPosition;

% Wrench map: force blocks plus moment arms about the body position.
wrenchMap = zeros(6, nVar);
for k = 1:nContact
    cols = 3 * k - 2:3 * k;
    wrenchMap(1:3, cols) = eye(3);
    r = contactsYaw(k, :).' - bodyYaw;
    wrenchMap(4:6, cols) = [0.0, -r(3), r(2); r(3), 0.0, -r(1); -r(2), r(1), 0.0];
end

% Constraint assembly in the yaw frame: decision variables are per-contact
% yaw-frame force components [fx fy fz], so the rolling direction is x.
mu = options.mu;
maxRoll = options.maxRollingForce;
nConstraintsPerContact = 8;
A = zeros(nContact * nConstraintsPerContact, nVar);
b = zeros(nContact * nConstraintsPerContact, 1);
row = 0;
for k = 1:nContact
    c = 3 * k - 2:3 * k;
    rows = row + (1:nConstraintsPerContact);
    % Linearized friction pyramid in the lateral direction.
    A(rows(1), c) = [0.0, 1.0, -mu];
    A(rows(2), c) = [0.0, -1.0, -mu];
    % Longitudinal (rolling) direction: friction pyramid, but the tighter
    % actuator-imposed rolling limit dominates on level ground.
    A(rows(3), c) = [1.0, 0.0, -mu];
    A(rows(4), c) = [-1.0, 0.0, -mu];
    % Normal force bounds.
    A(rows(5), c(3)) = -1.0;
    A(rows(6), c(3)) = 1.0;
    b(rows(6)) = options.maxNormalForce;
    % Continuous rolling-force limit (issue #45, 20 N per wheel).
    A(rows(7), c) = [1.0, 0.0, 0.0];
    b(rows(7)) = maxRoll;
    A(rows(8), c) = [-1.0, 0.0, 0.0];
    b(rows(8)) = maxRoll;
    row = row + nConstraintsPerContact;
end

W = diag(options.wrenchWeights(:));
H = wrenchMap.' * W * wrenchMap + options.forceRegularization * eye(nVar);
bias = zeros(nVar, 1);
bias(3:3:end) = -options.forceRegularization * options.nominalNormalForce;
f = -wrenchMap.' * W * desiredWrench + bias;

iA0 = options.activeSetIn;
if isempty(iA0) || numel(iA0) ~= size(A, 1)
    iA0 = false(size(A, 1), 1);
end
[x, exitflag, iA] = tachikomaActiveSetQP(H, f, A, b, zeros(0, nVar), zeros(0, 1), iA0);
if exitflag <= 0 || any(~isfinite(x))
    % Constraint-safe fallback: the unconstrained least-squares distribution
    % projected per foot into the friction/limit pyramid. Wrench tracking
    % degrades under over-demand, but the hardware-protecting constraints —
    % rolling force, normal range, friction — never do.
    x = (H \ (-f));
    x = reshape(x, 3, []).';
    x(:, 3) = min(max(x(:, 3), 0.0), options.maxNormalForce);
    rollingBound = min(options.maxRollingForce, mu .* x(:, 3));
    x(:, 1) = min(max(x(:, 1), -rollingBound), rollingBound);
    lateralBound = mu .* x(:, 3);
    x(:, 2) = min(max(x(:, 2), -lateralBound), lateralBound);
    x = reshape(x.', [], 1);
end

forces = reshape(x, 3, []).';
info = struct();
info.exitflag = exitflag;
info.activeSetOut = iA;
info.wrenchError = wrenchMap * x - desiredWrench;
end
