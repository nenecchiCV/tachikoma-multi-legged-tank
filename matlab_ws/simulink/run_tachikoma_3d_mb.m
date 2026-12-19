function [result, simOut] = run_tachikoma_3d_mb(seed, tEnd, scenario)
%RUN_TACHIKOMA_3D_MB Run the 4-leg 3-D multibody sensor-only closed loop.
%   The z bus is evaluation-only truth; the controller receives only the
%   packed measurement vector through the estimator/controller functions.
%   Noise randomness is carried by the scenario measurement vector so seeds
%   are reproducible in serial, parfeval, and parsim execution.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 6.0; end
if nargin < 3 || isempty(scenario), scenario = struct(); end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'plant')); addpath(fullfile(rootDir,'plant','multibody'));
addpath(fullfile(rootDir,'plant','actuator')); addpath(fullfile(rootDir,'plant','contact'));
addpath(fullfile(rootDir,'estimation')); addpath(fullfile(rootDir,'control'));
addpath(fullfile(rootDir,'control','mode'));
addpath(fullfile(rootDir,'evaluation')); addpath(fullfile(rootDir,'simulink'));
addpath(fullfile(rootDir,'simulink','multibody'));
modelName = 'tachikoma_3d_mb_closed_loop';
modelPath = fullfile(rootDir,'simulink',[modelName '.slx']);
if ~isfile(modelPath)
    build_tachikoma_3d_mb_closed_loop(modelName);
end
defineTachikomaBuses();
tachikomaScenarioDefaults();
if bdIsLoaded(modelName) && strcmp(get_param(modelName, 'Dirty'), 'on')
    close_system(modelName, 0);
end
if ~bdIsLoaded(modelName), load_system(modelPath); end
rng(seed);
simIn = tachikomaSimulationInput(seed, tEnd, scenario, modelName);
simOut = sim(simIn);
result = tachikoma3DResultFromSimOut(simOut, seed, scenario);
fprintf(['3D multibody step-jump harness: modeEnd=%d, xEnd=%.3f m, heightEnd=%.3f m, ', ...
    'maxAbsRoll=%.3f rad, maxAbsYaw=%.3f rad\n'], ...
    result.summary.modeEnd, result.summary.bodyXEnd, result.summary.bodyHeightEnd, ...
    result.phaseMetrics.maxAbsRoll, result.phaseMetrics.maxAbsYaw);
end
