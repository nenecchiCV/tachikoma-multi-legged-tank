function [result, simOut] = run_tachikoma_frame_closed_loop(seed, tEnd, makePlots, saveResults)
%RUN_TACHIKOMA_FRAME_CLOSED_LOOP Simulate and evaluate the Simulink MIL harness.
%   The Simulink model shares the same plant, sensor, estimator, and controller
%   functions as the script scenario. This runner reconstructs truth-only
%   evaluation signals after simulation; those signals do not enter control.

if nargin < 1 || isempty(seed)
    seed = 1;
end
if nargin < 2 || isempty(tEnd)
    tEnd = 6.0;
end
if nargin < 3 || isempty(makePlots)
    makePlots = false;
end
if nargin < 4 || isempty(saveResults)
    saveResults = false;
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'plant'));
addpath(fullfile(rootDir, 'estimation'));
addpath(fullfile(rootDir, 'control'));
addpath(fullfile(rootDir, 'evaluation'));
addpath(fullfile(rootDir, 'simulink'));

modelName = 'tachikoma_frame_closed_loop';
modelPath = fullfile(rootDir, 'simulink', [modelName '.slx']);
if ~isfile(modelPath)
    build_tachikoma_frame_closed_loop(modelName);
end
if ~bdIsLoaded(modelName)
    load_system(modelPath);
end

p = tachikomaFrameParams();
cp = tachikomaControllerParams();
set_param(modelName, 'StopTime', num2str(tEnd, '%.16g'));
rng(seed);
simOut = sim(modelName);

tsX = simOut.yout.get(1).Values;
tsU = simOut.yout.get(2).Values;
tsMode = simOut.yout.get(3).Values;
tsEst = simOut.yout.get(4).Values;
tsMeas = simOut.yout.get(5).Values;
tsZRef = simOut.yout.get(6).Values;
tsVDes = simOut.yout.get(7).Values;

time = tsX.Time(:).';
X = tsX.Data.';
U = tsU.Data.';
MODE = round(tsMode.Data(:).');
ESTV = tsEst.Data.';
MEASV = tsMeas.Data.';
nSteps = numel(time);

NORMAL = zeros(2, nSteps);
WALL = zeros(2, nSteps);
LEG_LEN = zeros(2, nSteps);
LEG_POWER = zeros(2, nSteps);
P_LIMIT = zeros(2, nSteps);
BODY_ACC = zeros(2, nSteps);
for k = 1:nSteps
    [~, plantInfo] = framePlantDeriv(X(:, k), U(:, k), p);
    NORMAL(:, k) = plantInfo.normalForce;
    WALL(:, k) = plantInfo.wallForce;
    LEG_LEN(:, k) = plantInfo.geom.legLen;
    LEG_POWER(:, k) = plantInfo.legPower;
    P_LIMIT(:, k) = plantInfo.pPosLimit;
    BODY_ACC(:, k) = plantInfo.bodyAcc;
end

EST = ESTV(1:6, :);
EST_LEN = ESTV(12:13, :);
EST_STEP = ESTV(31:32, :);
EST_CONTACT = logical(ESTV(24:25, :) > 0.5);
MEAS_STEP_DIST = MEASV(20, :);
MEAS_STEP_VALID = logical(MEASV(19, :) > 0.5);

result = struct();
result.seed = seed;
result.time = time;
result.dt = 0.0005;
result.params = p;
result.controllerParams = cp;
result.truth = struct();
result.truth.state = X;
result.truth.input = U;
result.truth.mode = MODE;
result.truth.zRef = tsZRef.Data(:).';
result.truth.vDes = tsVDes.Data(:).';
result.truth.normalForce = NORMAL;
result.truth.wallForce = WALL;
result.truth.legLen = LEG_LEN;
result.truth.legPower = LEG_POWER;
result.truth.pLimit = P_LIMIT;
result.truth.bodyAcc = BODY_ACC;
result.estimated = struct();
result.estimated.state = EST;
result.estimated.legLen = EST_LEN;
result.estimated.step = EST_STEP;
result.estimated.contact = EST_CONTACT;
result.measurement = struct();
result.measurement.stepDist = MEAS_STEP_DIST;
result.measurement.stepValid = MEAS_STEP_VALID;
result.controller = struct('mode', MODE(end));
result.evaluation = evaluate_step_jump(result);

if makePlots
    fig = plot_step_jump_result(result);
else
    fig = [];
end

if saveResults
    resultsDir = fullfile(rootDir, 'results');
    if ~isfolder(resultsDir)
        mkdir(resultsDir);
    end
    matPath = fullfile(resultsDir, 'step_jump_simulink_result.mat');
    save(matPath, 'result');
    result.matPath = matPath;
    if makePlots && ~isempty(fig)
        pngPath = fullfile(resultsDir, 'step_jump_simulink_summary.png');
        exportgraphics(fig, pngPath, 'Resolution', 180);
        result.pngPath = pngPath;
    end
end

fprintf('Simulink step-jump: success=%d, modeEnd=%d, clearance=%.3f m, wallPeak=%.1f N\n', ...
    result.evaluation.success, MODE(end), result.evaluation.clearanceMargin, result.evaluation.wallPeak);
end
