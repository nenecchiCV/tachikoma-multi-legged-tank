function result = run_step_jump_scenario(seed, tEnd, makePlots, saveResults)
%RUN_STEP_JUMP_SCENARIO Simulate floor driving and a self-height step jump.
%   Truth signals are logged for evaluation only. The sensor -> estimator ->
%   controller path is the only information flow used for control.

if nargin < 1 || isempty(seed)
    seed = 1;
end
if nargin < 2 || isempty(tEnd)
    tEnd = 6.0;
end
if nargin < 3 || isempty(makePlots)
    makePlots = true;
end
if nargin < 4 || isempty(saveResults)
    saveResults = true;
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'plant'));
addpath(fullfile(rootDir, 'estimation'));
addpath(fullfile(rootDir, 'control'));
addpath(fullfile(rootDir, 'evaluation'));

rng(seed);

p = tachikomaFrameParams();
cp = tachikomaControllerParams();
x = initialFrameState(p);
est = initFrameEstimator(p);
ctrl = initFrameController(cp);

dt = 0.0005;
controlDecimation = 2; % 1 kHz control from a 2 kHz integration step
nSteps = round(tEnd / dt);
time = (0:nSteps-1) * dt;

X = zeros(20, nSteps);
U = zeros(6, nSteps);
MODE = zeros(1, nSteps);
ZREF = zeros(1, nSteps);
VDES = zeros(1, nSteps);
NORMAL = zeros(2, nSteps);
WALL = zeros(2, nSteps);
LEG_LEN = zeros(2, nSteps);
LEG_POWER = zeros(2, nSteps);
P_LIMIT = zeros(2, nSteps);
EST = zeros(6, nSteps); % x z theta vx vz omega
EST_LEN = zeros(2, nSteps);
EST_STEP = zeros(2, nSteps); % distance, height
EST_CONTACT = false(2, nSteps);
MEAS_STEP_DIST = zeros(1, nSteps);
MEAS_STEP_VALID = false(1, nSteps);
BODY_ACC = zeros(2, nSteps);

u = zeros(6, 1);
ctrlInfo = struct('mode', ctrl.mode, 'zRef', 0, 'vDes', 0);

stepSensorDecimation = max(1, round(1 / (p.stepSensorRate * dt)));
nValid = nSteps;

for k = 1:nSteps
    t = time(k);

    [~, plantInfo] = framePlantDeriv(x, u, p);
    stepSample = mod(k - 1, stepSensorDecimation) == 0;
    meas = frameSensorModel(x, plantInfo, p, t, stepSample);
    est = updateFrameEstimator(est, meas, dt, p);

    if mod(k - 1, controlDecimation) == 0
        [ctrl, u, ctrlInfo] = updateFrameController(ctrl, est, controlDecimation * dt, p, cp);
    end

    X(:, k) = x;
    U(:, k) = u;
    MODE(k) = ctrlInfo.mode;
    ZREF(k) = ctrlInfo.zRef;
    VDES(k) = ctrlInfo.vDes;
    NORMAL(:, k) = plantInfo.normalForce;
    WALL(:, k) = plantInfo.wallForce;
    LEG_LEN(:, k) = plantInfo.geom.legLen;
    LEG_POWER(:, k) = plantInfo.legPower;
    P_LIMIT(:, k) = plantInfo.pPosLimit;
    EST(:, k) = [est.x; est.z; est.theta; est.vx; est.vz; est.omega];
    EST_LEN(:, k) = est.len;
    EST_STEP(:, k) = [est.stepDist; est.stepHeight];
    EST_CONTACT(:, k) = est.contact;
    MEAS_STEP_DIST(k) = meas.stepDist;
    MEAS_STEP_VALID(k) = meas.stepValid;
    BODY_ACC(:, k) = plantInfo.bodyAcc;

    x = framePlantStep(x, u, dt, p);

    if any(~isfinite(x)) || (ctrl.mode == cp.modeFault && ctrl.tMode > 0.20) || abs(x(2)) > 5
        nValid = k;
        break
    end
end

% Truncate preallocated logs when a failed jump reaches the supervisor's
% terminal fault state before the nominal end time.
time = time(1:nValid);
X = X(:, 1:nValid);
U = U(:, 1:nValid);
MODE = MODE(1:nValid);
ZREF = ZREF(1:nValid);
VDES = VDES(1:nValid);
NORMAL = NORMAL(:, 1:nValid);
WALL = WALL(:, 1:nValid);
LEG_LEN = LEG_LEN(:, 1:nValid);
LEG_POWER = LEG_POWER(:, 1:nValid);
P_LIMIT = P_LIMIT(:, 1:nValid);
EST = EST(:, 1:nValid);
EST_LEN = EST_LEN(:, 1:nValid);
EST_STEP = EST_STEP(:, 1:nValid);
EST_CONTACT = EST_CONTACT(:, 1:nValid);
MEAS_STEP_DIST = MEAS_STEP_DIST(1:nValid);
MEAS_STEP_VALID = MEAS_STEP_VALID(1:nValid);
BODY_ACC = BODY_ACC(:, 1:nValid);

result = struct();
result.seed = seed;
result.time = time;
result.dt = dt;
result.params = p;
result.controllerParams = cp;
result.truth = struct();
result.truth.state = X;
result.truth.input = U;
result.truth.mode = MODE;
result.truth.zRef = ZREF;
result.truth.vDes = VDES;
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
result.controller = ctrl;

evaluation = evaluate_step_jump(result);
result.evaluation = evaluation;

if saveResults
    outDir = fullfile(rootDir, 'results');
    if ~exist(outDir, 'dir')
        mkdir(outDir);
    end
    matPath = fullfile(outDir, 'step_jump_result.mat');
    save(matPath, 'result');
    result.matPath = matPath;
end

if makePlots
    fig = plot_step_jump_result(result);
    if saveResults
        outDir = fullfile(rootDir, 'results');
        pngPath = fullfile(outDir, 'step_jump_summary.png');
        exportgraphics(fig, pngPath, 'Resolution', 160);
        result.pngPath = pngPath;
    end
end

fprintf('step-jump scenario: success=%d, modeEnd=%d, clearance=%.3f m, wallPeak=%.1f N\n', ...
    evaluation.success, MODE(end), evaluation.clearanceMargin, evaluation.wallPeak);
end
