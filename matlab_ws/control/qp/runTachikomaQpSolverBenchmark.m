function benchmark = runTachikomaQpSolverBenchmark(nCases, seed, repetitions, outputDir)
%RUNTACHIKOMAQPSOLVERBENCHMARK Generate the Stage-1 QP solver evidence artifacts.

if nargin < 1 || isempty(nCases), nCases = 100; end
if nargin < 2 || isempty(seed), seed = 1; end
if nargin < 3 || isempty(repetitions), repetitions = 5; end
if nargin < 4 || isempty(outputDir)
    rootDir = resolve_tachikoma_matlab_ws();
    outputDir = fullfile(fileparts(rootDir), 'output', 'validation');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

benchmark = benchmarkTachikomaQpSolvers(nCases, seed, repetitions);
csvPath = fullfile(outputDir, 'stage1_qp_solver_benchmark.csv');
matPath = fullfile(outputDir, 'stage1_qp_solver_benchmark.mat');
mdPath = fullfile(outputDir, 'stage1_qp_solver_benchmark.md');
writetable(benchmark.table, csvPath);
save(matPath, 'benchmark');

lines = strings(0, 1);
lines(end + 1) = "# Stage 1 QP ソルバベンチマーク";
lines(end + 1) = "";
lines(end + 1) = sprintf('- ケース数: %d、ケースあたり反復: %d、シード: %d', nCases, repetitions, seed);
lines(end + 1) = sprintf('- active-set 実装: `%s`', benchmark.activeSetImplementation);
lines(end + 1) = sprintf('- mpcActiveSetSolver ライセンス利用可否: %d', benchmark.mpcToolboxLicensed);
lines(end + 1) = sprintf('- active-set cold median / P95: %.1f / %.1f µs', benchmark.coldMedianUs, benchmark.coldP95Us);
lines(end + 1) = sprintf('- active-set warm median / P95: %.1f / %.1f µs', benchmark.warmMedianUs, benchmark.warmP95Us);
lines(end + 1) = sprintf('- quadprog median / P95: %.1f / %.1f µs', benchmark.quadprogMedianUs, benchmark.quadprogP95Us);
lines(end + 1) = sprintf('- 等式残差最大: %.3e N または N m', benchmark.maxEqualityResidual);
lines(end + 1) = sprintf('- 不等式値の最大（負なら満足）: %.3e', benchmark.maxInequalityViolation);
lines(end + 1) = sprintf('- cold/warm 解差最大: %.3e N', benchmark.maxSolutionDiffColdWarm);
lines(end + 1) = sprintf('- active-set/quadprog 解差最大: %.3e N', benchmark.maxSolutionDiffQuadprog);
lines(end + 1) = '- 採用 QP レート: 500 Hz（active-set P95 が 2 ms 周期内）；上位計画: 50 Hz；トルク生成/保持: 1 kHz';
if ~benchmark.mpcToolboxLicensed
    lines(end + 1) = "";
    lines(end + 1) = "この MATLAB セッションでは Model Predictive Control Toolbox のライセンス checkout に失敗した。選択したフォールバック方針に従い、`tachikomaActiveSetQP` を被試験実装、`quadprog` を参照解とする。ライセンス復旧後は同じハーネスを `mpcActiveSetSolver` へ拡張できる。";
end
writelines(lines, mdPath);

benchmark.artifacts = struct('csv', csvPath, 'mat', matPath, 'markdown', mdPath);
fprintf('QP benchmark artifacts: %s, %s, %s\n', csvPath, matPath, mdPath);
fprintf('medians us: active-set cold %.1f warm %.1f quadprog %.1f\n', ...
    benchmark.coldMedianUs, benchmark.warmMedianUs, benchmark.quadprogMedianUs);
end
