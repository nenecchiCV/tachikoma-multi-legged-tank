function benchmark = benchmarkTachikomaQpSolvers(nCases, seed, repetitions)
%BENCHMARKTACHIKOMAQPSOLVERS Compare a small active-set QP with quadprog.
%   The benchmark uses deterministic contact-force allocation problems with
%   six wrench equality constraints and 24 friction/normal-force inequality
%   constraints. Cold-start, warm-start active-set, and quadprog timing are
%   reported separately so embedded and desktop implications are explicit.

if nargin < 1 || isempty(nCases), nCases = 100; end
if nargin < 2 || isempty(seed), seed = 1; end
if nargin < 3 || isempty(repetitions), repetitions = 3; end

mpcAvailable = license('test', 'MPC_Toolbox') && exist('mpcActiveSetSolver', 'file') ~= 0;
asOptions = struct('MaxIterations', 100, 'ConstraintTolerance', 1e-9, ...
    'MultiplierTolerance', 1e-8);
qpOptions = optimoptions('quadprog', 'Display', 'off', ...
    'Algorithm', 'interior-point-convex', 'OptimalityTolerance', 1e-9, ...
    'ConstraintTolerance', 1e-9);

warmupProblem = generateTachikomaContactForceQp(seed, 0);
tachikomaActiveSetQP(warmupProblem.H, warmupProblem.f, warmupProblem.A, warmupProblem.b, ...
    warmupProblem.Aeq, warmupProblem.beq, warmupProblem.iA0, asOptions);
quadprog(warmupProblem.H, warmupProblem.f, warmupProblem.A, warmupProblem.b, ...
    warmupProblem.Aeq, warmupProblem.beq, [], [], [], qpOptions);

rows = repmat(struct('caseIndex', 0, 'coldTimeUs', NaN, 'warmTimeUs', NaN, ...
    'quadprogTimeUs', NaN, 'coldActiveCount', NaN, 'coldIterations', NaN, 'warmIterations', NaN, ...
    'quadprogIterations', NaN, 'coldFlag', NaN, 'warmFlag', NaN, ...
    'quadprogFlag', NaN, 'maxColdWarmDiff', NaN, 'maxColdQuadprogDiff', NaN, ...
    'equalityResidual', NaN, 'inequalityMax', NaN), nCases, 1);
iAWarm = false(24, 1);
for caseIndex = 1:nCases
    problem = generateTachikomaContactForceQp(seed, caseIndex);

    tic;
    for rep = 1:repetitions
        [xCold, coldFlag, iACold] = tachikomaActiveSetQP(problem.H, problem.f, ...
            problem.A, problem.b, problem.Aeq, problem.beq, problem.iA0, asOptions);
    end
    coldTime = toc / repetitions;

    tic;
    for rep = 1:repetitions
        [xWarm, warmFlag, iAWarmNext] = tachikomaActiveSetQP(problem.H, problem.f, ...
            problem.A, problem.b, problem.Aeq, problem.beq, iAWarm, asOptions);
    end
    warmTime = toc / repetitions;
    iAWarm = iAWarmNext;

    tic;
    for rep = 1:repetitions
        [xQuadprog, ~, quadprogFlag, output] = quadprog(problem.H, problem.f, ...
            problem.A, problem.b, problem.Aeq, problem.beq, [], [], [], qpOptions);
    end
    quadprogTime = toc / repetitions;

    rows(caseIndex).caseIndex = caseIndex;
    rows(caseIndex).coldTimeUs = 1e6 * coldTime;
    rows(caseIndex).warmTimeUs = 1e6 * warmTime;
    rows(caseIndex).quadprogTimeUs = 1e6 * quadprogTime;
    rows(caseIndex).coldActiveCount = nnz(iACold);
    rows(caseIndex).coldIterations = coldFlag;
    rows(caseIndex).warmIterations = warmFlag;
    rows(caseIndex).quadprogIterations = output.iterations;
    rows(caseIndex).coldFlag = coldFlag;
    rows(caseIndex).warmFlag = warmFlag;
    rows(caseIndex).quadprogFlag = quadprogFlag;
    rows(caseIndex).maxColdWarmDiff = max(abs(xCold - xWarm));
    rows(caseIndex).maxColdQuadprogDiff = max(abs(xCold - xQuadprog));
    xReference = xCold;
    rows(caseIndex).equalityResidual = norm(problem.Aeq * xReference - problem.beq, inf);
    rows(caseIndex).inequalityMax = max(problem.A * xReference - problem.b);
end

benchmark = struct();
benchmark.table = struct2table(rows);
benchmark.mpcToolboxLicensed = mpcAvailable;
benchmark.activeSetImplementation = "tachikomaActiveSetQP";
benchmark.coldMedianUs = median(benchmark.table.coldTimeUs, 'omitnan');
benchmark.warmMedianUs = median(benchmark.table.warmTimeUs, 'omitnan');
benchmark.quadprogMedianUs = median(benchmark.table.quadprogTimeUs, 'omitnan');
benchmark.coldP95Us = percentileLocal(benchmark.table.coldTimeUs, 95);
benchmark.warmP95Us = percentileLocal(benchmark.table.warmTimeUs, 95);
benchmark.quadprogP95Us = percentileLocal(benchmark.table.quadprogTimeUs, 95);
benchmark.maxSolutionDiffColdWarm = max(benchmark.table.maxColdWarmDiff);
benchmark.maxSolutionDiffQuadprog = max(benchmark.table.maxColdQuadprogDiff);
benchmark.maxEqualityResidual = max(benchmark.table.equalityResidual);
benchmark.maxInequalityViolation = max(benchmark.table.inequalityMax);
benchmark.allActiveSetOptimal = all(benchmark.table.coldFlag > 0) && all(benchmark.table.warmFlag > 0);
benchmark.allQuadprogOptimal = all(benchmark.table.quadprogFlag > 0);
benchmark.nCases = nCases;
benchmark.seed = seed;
benchmark.repetitions = repetitions;
end

function value = percentileLocal(x, percentile)
x = sort(x(isfinite(x)));
if isempty(x)
    value = NaN;
    return;
end
index = 1 + (numel(x) - 1) * percentile / 100;
lo = floor(index);
hi = ceil(index);
value = x(lo) + (index - lo) * (x(hi) - x(lo));
end
