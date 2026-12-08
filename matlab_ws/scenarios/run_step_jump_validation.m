function summary = run_step_jump_validation(seeds, tEnd)
%RUN_STEP_JUMP_VALIDATION Run repeated noisy step-jump scenarios.
%   SUMMARY = RUN_STEP_JUMP_VALIDATION(SEEDS, TEND) evaluates the nominal
%   closed-loop scenario for each seed and writes a CSV summary to
%   matlab_ws/results/step_jump_seed_summary.csv.

if nargin < 1 || isempty(seeds)
    seeds = 1:5;
end
if nargin < 2 || isempty(tEnd)
    tEnd = 6.0;
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'plant'));
addpath(fullfile(rootDir, 'estimation'));
addpath(fullfile(rootDir, 'control'));
addpath(fullfile(rootDir, 'evaluation'));

rows = repmat(struct(), numel(seeds), 1);
for k = 1:numel(seeds)
    result = run_step_jump_scenario(seeds(k), tEnd, false, false);
    ev = result.evaluation;
    rows(k).seed = seeds(k);
    rows(k).success = double(ev.success);
    rows(k).modeEnd = result.truth.mode(end);
    rows(k).clearanceMargin_m = ev.clearanceMargin;
    rows(k).wallPeak_N = ev.wallPeak;
    rows(k).rmseZ_m = ev.rmseZ;
    rows(k).rmseVz_mps = ev.rmseVz;
    rows(k).rmseVx_mps = ev.rmseVx;
    rows(k).rmseTheta_rad = ev.rmseTheta;
    rows(k).peakLegPowerPair_W = max(ev.peakLegPower);
    rows(k).liftoffTime_s = ev.liftoffTime;
    rows(k).landingTime_s = ev.landingTime;
    rows(k).finishTime_s = ev.finishTime;
end

summary = struct2table(rows);
resultsDir = fullfile(rootDir, 'results');
if ~isfolder(resultsDir)
    mkdir(resultsDir);
end
csvPath = fullfile(resultsDir, 'step_jump_seed_summary.csv');
writetable(summary, csvPath);

fprintf('step-jump validation: %d/%d successful, min clearance %.3f m, max wall %.1f N\n', ...
    sum(summary.success), height(summary), min(summary.clearanceMargin_m), max(summary.wallPeak_N));
fprintf('summary written: %s\n', csvPath);
end
