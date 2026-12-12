function summary = run_constrained_mil_baseline(seeds, tEnd, outputFile)
%RUN_CONSTRAINED_MIL_BASELINE Evaluate the reduced-order MIL at multibody speed limits.
%   The planar frame plant does not model the multibody wheel-motor friction
%   explicitly. This baseline therefore constrains the speed references and
%   traction-force caps to the values used by the planar-multibody design, and
%   reports the resulting seeds as the S3-2 comparison baseline.

if nargin < 1 || isempty(seeds)
    seeds = 1:5;
end
if nargin < 2 || isempty(tEnd)
    tEnd = 6.0;
end
if nargin < 3 || isempty(outputFile)
    outputFile = '';
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
for rel = {'plant','estimation','control','evaluation','scenarios'}
    addpath(fullfile(rootDir, rel{1}));
end

constraints = struct( ...
    'vDrive', 1.15, ...
    'vJump', 1.10, ...
    'triggerDist', 0.50, ...
    'wheelForceTotalMax', 80, ...
    'wheelKp', 40.0, ...
    'jumpWheelForceMax', 37.0);

rows = repmat(struct( ...
    'seed', NaN, 'success', false, 'modeEnd', NaN, ...
    'clearanceMargin', NaN, 'wallPeak', NaN, ...
    'peakLegPowerFront', NaN, 'peakLegPowerRear', NaN, ...
    'liftoffTime', NaN, 'landingTime', NaN, 'finishTime', NaN, ...
    'maxVz', NaN, 'finalTheta', NaN), numel(seeds), 1);

tachikomaControllerParamOverrides(constraints);
cleanup = onCleanup(@() tachikomaControllerParamOverrides([]));
for k = 1:numel(seeds)
    result = run_step_jump_scenario(seeds(k), tEnd, false, false);
    ev = result.evaluation;
    rows(k).seed = seeds(k);
    rows(k).success = ev.success;
    rows(k).modeEnd = result.truth.mode(end);
    rows(k).clearanceMargin = ev.clearanceMargin;
    rows(k).wallPeak = ev.wallPeak;
    rows(k).peakLegPowerFront = ev.peakLegPower(1);
    rows(k).peakLegPowerRear = ev.peakLegPower(2);
    rows(k).liftoffTime = ev.liftoffTime;
    rows(k).landingTime = ev.landingTime;
    rows(k).finishTime = ev.finishTime;
    rows(k).maxVz = ev.maxVz;
    rows(k).finalTheta = ev.finalTheta;
end

summary = struct();
summary.constraints = constraints;
summary.seeds = seeds;
summary.rows = rows;
summary.table = struct2table(rows);

if ~isempty(outputFile)
    save(outputFile, 'summary');
end
end
