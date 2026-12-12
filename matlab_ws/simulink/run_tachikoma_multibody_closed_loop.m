function [result, simOut] = run_tachikoma_multibody_closed_loop(seed, tEnd)
%RUN_TACHIKOMA_MULTIBODY_CLOSED_LOOP Run the multibody sensor-only harness.
%   The z bus is evaluation-only truth; the controller receives only the
%   packed measurement vector through the same estimator/controller functions
%   as the reduced-order MIL harness.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 6.0; end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'plant')); addpath(fullfile(rootDir,'plant','multibody'));
addpath(fullfile(rootDir,'plant','actuator')); addpath(fullfile(rootDir,'plant','contact'));
addpath(fullfile(rootDir,'estimation')); addpath(fullfile(rootDir,'control'));
addpath(fullfile(rootDir,'evaluation')); addpath(fullfile(rootDir,'simulink'));
modelName = 'tachikoma_multibody_closed_loop';
modelPath = fullfile(rootDir,'simulink',[modelName '.slx']);
if ~isfile(modelPath)
    build_tachikoma_multibody_closed_loop(modelName);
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
    result.uCmd = simOut.yout.get(6).Values;
end
result.summary = struct( ...
    'modeEnd', round(mode.Data(end)), ...
    'bodyHeightEnd', raw(3,end), ...
    'bodyXEnd', raw(1,end), ...
    'pitchEnd', raw(5,end), ...
    'maxStepContactX', max([abs(raw(28,:)), abs(raw(34,:))]), ...
    'maxStepContactZ', max([abs(raw(29,:)), abs(raw(35,:))]) ...
);
result.phaseMetrics = evaluate_multibody_phase_metrics(result);
fprintf(['Multibody step-jump harness: modeEnd=%d, xEnd=%.3f m, heightEnd=%.3f m, ', ...
    'boostExitOmega=%.3f rad/s\n'], ...
    result.summary.modeEnd, result.summary.bodyXEnd, result.summary.bodyHeightEnd, ...
    result.phaseMetrics.boostExit.omega);
end
