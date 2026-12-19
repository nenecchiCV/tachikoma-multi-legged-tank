function [x, exitflag, iA, lambda] = tachikomaActiveSetQP(H, f, A, b, Aeq, beq, iA0, options)
%TACHIKOMAACTIVESETQP Small dense convex-QP active-set solver.
%   Solves min 0.5*x'*H*x + f'*x subject to A*x <= b and Aeq*x = beq.
%   The implementation follows the repository-local fallback selected for
%   Stage 1 when the Model Predictive Control Toolbox license is unavailable.
%   It is intended for small dense allocation problems, not as a general
%   replacement for a production QP solver. Exit flags are compatible with
%   mpcActiveSetSolver: positive is optimal (iteration count), zero is the
%   iteration limit, -1 is apparently infeasible, and -2 is numerical failure.

if nargin < 8 || isempty(options)
    options = struct();
end
maxIterations = optionValue(options, 'MaxIterations', 100);
constraintTolerance = optionValue(options, 'ConstraintTolerance', 1e-9);
multiplierTolerance = optionValue(options, 'MultiplierTolerance', 1e-8);
if isempty(Aeq)
    Aeq = zeros(0, numel(f));
    beq = zeros(0, 1);
end
if isempty(A)
    A = zeros(0, numel(f));
    b = zeros(0, 1);
end
if nargin < 7 || isempty(iA0)
    active = false(size(A, 1), 1);
else
    active = logical(iA0(:));
end

mIneq = size(A, 1);
nEqual = size(Aeq, 1);
x = NaN(numel(f), 1);
exitflag = 0;
lambda = struct('ineqlin', zeros(mIneq, 1), 'eqlin', zeros(nEqual, 1));
seenStates = zeros(maxIterations + 1, 1);
stateKey = activeStateKey(active);
seenStates(1) = stateKey;

for iteration = 1:maxIterations
    C = [Aeq; A(active, :)];
    d = [beq; b(active)];
    [x, nu, equalityResidual] = solveEqualityConstrainedQp(H, f, C, d);
    if any(~isfinite(x)) || equalityResidual > max(1e-8, 100 * constraintTolerance)
        exitflag = -1;
        iA = active;
        return;
    end

    violation = A * x - b;
    inactiveViolation = violation;
    inactiveViolation(active) = -Inf;
    [maxViolation, worstIndex] = max(inactiveViolation);
    if maxViolation > constraintTolerance
        active(worstIndex) = true;
    else
        activeMultipliers = nu(nEqual + 1:end);
        if isempty(activeMultipliers) || all(activeMultipliers >= -multiplierTolerance)
            exitflag = iteration;
            iA = active;
            lambda.ineqlin(active) = max(0.0, activeMultipliers);
            lambda.eqlin = nu(1:nEqual);
            return;
        end
        [~, dropLocal] = min(activeMultipliers);
        activeIndices = find(active);
        active(activeIndices(dropLocal)) = false;
    end

    stateKey = activeStateKey(active);
    if any(seenStates(1:iteration) == stateKey)
        exitflag = -2;
        iA = active;
        return;
    end
    if iteration + 1 <= numel(seenStates)
        seenStates(iteration + 1) = stateKey;
    end
end
iA = active;
end

function [x, nu, equalityResidual] = solveEqualityConstrainedQp(H, f, C, d)
if isempty(C)
    x = -H \ f;
    nu = zeros(0, 1);
    equalityResidual = 0.0;
    return;
end
n = numel(f);
m = size(C, 1);
kkt = [H, C'; C, zeros(m, m)];
rhs = [-f; d];
warningState = warning('off', 'MATLAB:nearlySingularMatrix');
sol = kkt \ rhs;
warning(warningState);
useDirect = all(isfinite(sol)) && norm(C * sol(1:n) - d, inf) < 1e-8;
if useDirect
    x = sol(1:n);
    nu = sol(n + 1:end);
else
    x0 = pinv(C) * d;
    Z = null(C);
    if isempty(Z)
        x = x0;
    else
        reducedHessian = Z' * (H * Z);
        reducedRhs = -Z' * (H * x0 + f);
        z = reducedHessian \ reducedRhs;
        x = x0 + Z * z;
    end
    nu = pinv(C') * (-(H * x + f));
end
equalityResidual = norm(C * x - d, inf);
end

function key = activeStateKey(active)
weights = 2 .^ (0:numel(active) - 1).';
key = sum(weights(active));
end

function value = optionValue(options, name, defaultValue)
if isstruct(options) && isfield(options, name) && ~isempty(options.(name))
    value = options.(name);
else
    value = defaultValue;
end
end
