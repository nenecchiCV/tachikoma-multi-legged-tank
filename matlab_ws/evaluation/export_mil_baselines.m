function baselinePath = export_mil_baselines(seeds, tEnd)
%EXPORT_MIL_BASELINES Freeze current planar MIL seed results as regression baselines.
if nargin < 1, seeds = 1:5; end
if nargin < 2, tEnd = 6.0; end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'scenarios'), fullfile(rootDir, 'simulink'), ...
    fullfile(rootDir, 'evaluation'));
records = struct('seed', {}, 'metrics', {}, 'scriptCommon', {}, 'simulinkCommon', {});
for seed = seeds
    scriptResult = run_step_jump_scenario(seed, tEnd, false, false);
    simulinkResult = run_tachikoma_frame_closed_loop(seed, tEnd, false, false);
    rec = struct();
    rec.seed = seed;
    rec.metrics = scriptResult.evaluation;
    rec.scriptCommon = compactCommon(normalize_step_jump_result(scriptResult, "planar-mil-script"));
    rec.simulinkCommon = compactCommon(normalize_step_jump_result(simulinkResult, "planar-mil-simulink"));
    records(end+1) = rec; %#ok<AGROW>
end
baseline = struct('created', datetime('now'), 'tEnd', tEnd, ...
    'tolerances', step_jump_regression_tolerances(), 'records', records, ...
    'note', "Stage-1 baseline generated after skeleton parameter unification");
outDir = fullfile(rootDir, 'baselines');
if ~isfolder(outDir), mkdir(outDir); end
baselinePath = fullfile(outDir, 'step_jump_mil_baseline.mat');
save(baselinePath, 'baseline');
end

function compact = compactCommon(common)
% Keep seed-matched regression shape while avoiding multi-megabyte full-rate logs.
idx = unique([1:20:numel(common.time), numel(common.time)]);
compact = common;
compact.downsampleFactor = 20;
compact.time = common.time(idx);
compact.mode = common.mode(idx);
for group = ["truth", "estimated", "command", "contact"]
    if ~isfield(common, group), continue; end
    fields = fieldnames(common.(group));
    for k = 1:numel(fields)
        value = common.(group).(fields{k});
        if isnumeric(value) && ndims(value) == 2 && size(value, 2) == numel(common.time)
            compact.(group).(fields{k}) = value(:, idx);
        end
    end
end
if isfield(compact, 'measurement')
    compact = rmfield(compact, 'measurement');
end
end
