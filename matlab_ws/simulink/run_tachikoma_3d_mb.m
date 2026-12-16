function [result, simOut] = run_tachikoma_3d_mb(seed, tEnd)
%RUN_TACHIKOMA_3D_MB Run the 4-leg 3-D multibody sensor-only closed loop.
%   The z bus is evaluation-only truth; the controller receives only the
%   packed measurement vector through the estimator/controller functions.
%   Noise randomness is seeded with RNG(SEED) exactly as in the planar
%   multibody harness so seeds are comparable across models.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 6.0; end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'plant')); addpath(fullfile(rootDir,'plant','multibody'));
addpath(fullfile(rootDir,'plant','actuator')); addpath(fullfile(rootDir,'plant','contact'));
addpath(fullfile(rootDir,'estimation')); addpath(fullfile(rootDir,'control'));
addpath(fullfile(rootDir,'evaluation')); addpath(fullfile(rootDir,'simulink'));
addpath(fullfile(rootDir,'simulink','multibody'));
modelName = 'tachikoma_3d_mb_closed_loop';
modelPath = fullfile(rootDir,'simulink',[modelName '.slx']);
if ~isfile(modelPath)
    build_tachikoma_3d_mb_closed_loop(modelName);
end
defineTachikomaBuses();
if ~bdIsLoaded(modelName), load_system(modelPath); end
set_param(modelName,'StopTime',num2str(tEnd,15));
rng(seed);
simOut = sim(modelName);

measurement = simOut.yout.get(1).Values;
mode = simOut.yout.get(2).Values;
sens = simOut.yout.get(3).Values;
z = simOut.yout.get(4).Values;
raw = squeeze(sens.Data);
result = struct();
result.seed = seed;
result.time = sens.Time(:).';
result.measurement = measurement;
result.mode = mode;
result.sensRaw = raw;
result.truthBus = z;
if simOut.yout.numElements >= 6
    result.estState = simOut.yout.get(5).Values;
    result.ctrlOut = simOut.yout.get(6).Values;
end
% sens body position channels are simulation coordinates x-forward/y-up/z-right.
result.summary = struct( ...
    'modeEnd', round(mode.Data(end)), ...
    'bodyXEnd', raw(16,end), ...
    'bodyHeightEnd', raw(17,end), ...
    'bodyLateralEnd', raw(18,end) ...
);
result.phaseMetrics = evaluate_3d_phase_metrics(result);
fprintf(['3D multibody step-jump harness: modeEnd=%d, xEnd=%.3f m, heightEnd=%.3f m, ', ...
    'maxAbsRoll=%.3f rad, maxAbsYaw=%.3f rad\n'], ...
    result.summary.modeEnd, result.summary.bodyXEnd, result.summary.bodyHeightEnd, ...
    result.phaseMetrics.maxAbsRoll, result.phaseMetrics.maxAbsYaw);
end
