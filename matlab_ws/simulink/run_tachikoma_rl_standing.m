function [result, simOut] = run_tachikoma_rl_standing(seed, tEnd, scenario)
%RUN_TACHIKOMA_RL_STANDING Run the RL standing policy Simscape MIL harness.
%   The z bus and the raw sens vector are evaluation-only truth; estimation
%   and control consume only the packed measurement vector. The returned
%   result carries the truth trace in robot coordinates and in the logical
%   joint convention so it can be compared against the Isaac Lab trace with
%   compareSimToSimResponse.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 5.0; end
if nargin < 3 || isempty(scenario), scenario = struct(); end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'plant')); addpath(fullfile(rootDir,'plant','multibody'));
addpath(fullfile(rootDir,'plant','actuator')); addpath(fullfile(rootDir,'plant','contact'));
addpath(fullfile(rootDir,'estimation')); addpath(fullfile(rootDir,'estimation','walking'));
addpath(fullfile(rootDir,'control'));
addpath(fullfile(rootDir,'rl'));
addpath(fullfile(rootDir,'evaluation')); addpath(fullfile(rootDir,'simulink'));
addpath(fullfile(rootDir,'simulink','multibody'));
modelName = 'tachikoma_rl_closed_loop';
modelPath = fullfile(rootDir,'simulink',[modelName '.slx']);
if ~isfile(modelPath)
    build_tachikoma_rl_closed_loop(modelName);
end
defineTachikomaBuses();
tachikomaScenarioDefaults();
if bdIsLoaded(modelName) && strcmp(get_param(modelName, 'Dirty'), 'on')
    close_system(modelName, 0);
end
if ~bdIsLoaded(modelName), load_system(modelPath); end
clear loadStandingPolicyMLP % drop cached weights of an earlier export
rng(seed);
simIn = tachikomaSimulationInput(seed, tEnd, scenario, modelName);
simOut = sim(simIn);

measurement = simOut.yout.get(1).Values;
sens = simOut.yout.get(2).Values;
raw = squeeze(sens.Data);
time = sens.Time(:);
nSteps = numel(time);

% Truth extraction in robot coordinates (x forward, y left, z up).
bodyPosition = zeros(nSteps, 3);
bodyEuler = zeros(nSteps, 3);
bodyLinVel = zeros(nSteps, 3);
jointPosition = zeros(nSteps, 12);
for k = 1:nSteps
    v = raw(:, k);
    posSim = v(16:18);
    bodyPosition(k, :) = [posSim(1), -posSim(3), posSim(2)];
    velSim = v(19:21);
    bodyLinVel(k, :) = [velSim(1), -velSim(3), velSim(2)];
    Rsim = reshape(v(1:9), 3, 3);
    R = simToRobotRotation3D(Rsim);
    bodyEuler(k, :) = rotationMatrixToEuler3D(R).';
    legFlat = zeros(1, 12);
    for leg = 1:4
        base = 22 + (leg - 1) * 40;
        roll = v(base);
        hipPitch = v(base + 1);
        kneeAbs = hipPitch + v(base + 2);
        legFlat((leg - 1) * 3 + (1:3)) = [roll, hipPitch, kneeAbs];
    end
    jointPosition(k, :) = legFlat;
end

estopLog = [];
if simOut.yout.numElements >= 6
    estopLog = simOut.yout.get(6).Values;
end

result = struct();
result.seed = seed;
result.scenario = scenario;
result.time = time;
result.measurement = measurement;
result.sensRaw = raw;
result.truth = struct('bodyPosition', bodyPosition, 'bodyEuler', bodyEuler, ...
    'bodyLinVel', bodyLinVel, 'jointPosition', jointPosition);
if ~isempty(estopLog)
    result.estop = estopLog.Data(:);
else
    result.estop = zeros(nSteps, 1);
end

% Standing quality metrics.
settle = time >= min(1.0, time(end));
result.metrics = struct();
result.metrics.maxAbsRollDeg = rad2deg(max(abs(bodyEuler(settle, 1))));
result.metrics.maxAbsPitchDeg = rad2deg(max(abs(bodyEuler(settle, 2))));
result.metrics.heightEnd = bodyPosition(end, 3);
result.metrics.heightMin = min(bodyPosition(:, 3));
result.metrics.driftXyEnd = norm(bodyPosition(end, 1:2) - bodyPosition(1, 1:2));
result.metrics.estopTriggered = any(result.estop > 0.5);
result.metrics.fell = min(bodyPosition(:, 3)) < 0.20;

% Trace in compareSimToSimResponse form.
result.trace = struct('time', time, 'bodyPosition', bodyPosition, ...
    'bodyEuler', bodyEuler, 'jointPosition', jointPosition);

fprintf(['RL standing harness: tEnd=%.2f s, heightEnd=%.3f m, maxRoll=%.2f deg, ', ...
    'maxPitch=%.2f deg, driftXY=%.3f m, estop=%d\n'], ...
    time(end), result.metrics.heightEnd, result.metrics.maxAbsRollDeg, ...
    result.metrics.maxAbsPitchDeg, result.metrics.driftXyEnd, result.metrics.estopTriggered);
end
