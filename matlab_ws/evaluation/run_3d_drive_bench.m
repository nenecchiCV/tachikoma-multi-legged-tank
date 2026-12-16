function [metrics, result, diag, T] = run_3d_drive_bench(seed, tEnd, overrides)
%RUN_3D_DRIVE_BENCH Run the flat-ground Stage-5 drive bench.

if nargin < 1 || isempty(seed)
    seed = 1;
end
if nargin < 2 || isempty(tEnd)
    tEnd = 3.0;
end
if nargin < 3 || isempty(overrides)
    overrides = struct();
end
if ~isfield(overrides, 'triggerDist')
    overrides.triggerDist = -1.0;
end

cleanupObj = onCleanup(@() tachikomaControllerParamOverrides([]));
tachikomaControllerParamOverrides(overrides);
result = run_tachikoma_3d_mb(seed, tEnd);
tachikomaControllerParamOverrides([]);

metrics = evaluate_3d_drive_bench(result);
[diag, T] = diagnose_3d_drive_trace(result, (0.24:0.02:min(2.0, tEnd)).');

fprintf('3D drive bench seed%d: pass=%d mode=%d x=%.3f vx=%.3f err=%.3f pitch steady/max=[%.2f %.2f] deg estErr=%.3f\n', ...
    seed, metrics.pass, metrics.modeEnd, metrics.xEnd, metrics.vxSteadyMean, ...
    metrics.vxSteadyError, metrics.pitchSteadyAbsMaxDeg, metrics.pitchStartupPeakDeg, ...
    metrics.estVxSteadyErrorMax);
end
