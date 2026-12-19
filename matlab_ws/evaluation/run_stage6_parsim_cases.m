function [T, metrics, results] = run_stage6_parsim_cases(cases, tEnd, options)
%RUN_STAGE6_PARSIM_CASES Run reusable chunked parsim Stage-6 campaigns.
%   CASES is a struct array with fields seed, scenario, optional label, and
%   optional successMode ("jump" or "drive"; default "jump"). Large campaigns
%   are split into chunks so variable-step Simscape logs are converted to
%   compact metrics before the next parsim batch. The function itself uses
%   parsim for every chunk; scenario variables are explicit SimulationInput
%   variables and measurement noise seeds travel with the model input.
%
%   Outputs are a flat evidence table, one compact metrics struct per case,
%   and optionally full converted results when RETURNRESULTS is true.

arguments
    cases (1, :) struct
    tEnd (1, 1) double = 6.0
    options.chunkSize (1, 1) double = 6
    options.returnResults (1, 1) logical = false
    options.showProgress (1, 1) logical = false
    options.stopOnError (1, 1) logical = false
    options.outputBaseName string = ""
    options.extraMetricsFcn = []
end

rootDir = resolve_tachikoma_matlab_ws();
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','control/mode','evaluation','simulink','simulink/multibody'}
    addpath(fullfile(rootDir, rel{1}));
end
modelName = 'tachikoma_3d_mb_closed_loop';
modelPath = fullfile(rootDir, 'simulink', [modelName '.slx']);
if ~isfile(modelPath)
    build_tachikoma_3d_mb_closed_loop(modelName);
end
if bdIsLoaded(modelName) && strcmp(get_param(modelName, 'Dirty'), 'on')
    close_system(modelName, 0);
end
load_system(modelPath);
defineTachikomaBuses();
tachikomaScenarioDefaults();

nCases = numel(cases);
metricsCell = cell(nCases, 1);
rows = cell(nCases, 1);
if options.returnResults
    results = cell(nCases, 1);
else
    results = [];
end
chunkSize = max(1, round(options.chunkSize));
for chunkStart = 1:chunkSize:nCases
    chunkEnd = min(nCases, chunkStart + chunkSize - 1);
    nChunk = chunkEnd - chunkStart + 1;
    inputCells = cell(1, nChunk);
    for k = 1:nChunk
        caseIndex = chunkStart + k - 1;
        c = cases(caseIndex);
        if ~isfield(c, 'scenario') || isempty(c.scenario)
            c.scenario = struct();
        end
        if ~isfield(c, 'seed') || isempty(c.seed)
            c.seed = caseIndex;
        end
        inputCells{k} = tachikomaSimulationInput(c.seed, tEnd, c.scenario, modelName);
    end
    simInputs = [inputCells{:}];
    progressValue = "off";
    if options.showProgress
        progressValue = "on";
    end
    simOuts = parsim(simInputs, 'ShowProgress', progressValue, ...
        'SetupFcn', @stage6_parsim_worker_setup, ...
        'StopOnError', options.stopOnError);
    for k = 1:nChunk
        caseIndex = chunkStart + k - 1;
        c = cases(caseIndex);
        if ~isfield(c, 'scenario') || isempty(c.scenario)
            c.scenario = struct();
        end
        if ~isfield(c, 'seed') || isempty(c.seed)
            c.seed = caseIndex;
        end
        simOut = simOuts(k);
        errorMessage = "";
        if isprop(simOut, 'ErrorMessage') && ~isempty(simOut.ErrorMessage)
            errorMessage = string(simOut.ErrorMessage);
        end
        if errorMessage == ""
            result = tachikoma3DResultFromSimOut(simOut, c.seed, c.scenario);
            oneMetrics = evaluate_stage6_scenario_metrics(result);
            if ~isempty(options.extraMetricsFcn)
                oneMetrics.extra = options.extraMetricsFcn(result, oneMetrics, c);
            end
            if options.returnResults
                results{caseIndex} = result;
            end
        else
            oneMetrics = emptyMetricsForFailedCase(c.seed, c.scenario);
        end
        oneMetrics.caseIndex = caseIndex;
        oneMetrics.errorMessage = errorMessage;
        if isfield(c, 'label')
            oneMetrics.label = string(c.label);
        else
            oneMetrics.label = "case" + caseIndex;
        end
        if isfield(c, 'successMode')
            oneMetrics.successMode = string(c.successMode);
        else
            oneMetrics.successMode = "jump";
        end
        if isfield(c, 'group')
            oneMetrics.group = string(c.group);
        else
            oneMetrics.group = "unspecified";
        end
        if isfield(c, 'magnitude')
            oneMetrics.magnitude = c.magnitude;
        else
            oneMetrics.magnitude = NaN;
        end
        if isfield(c, 'units')
            oneMetrics.units = string(c.units);
        else
            oneMetrics.units = "";
        end
        if oneMetrics.successMode == "jump"
            [oneMetrics.scenarioPassed, jumpGates] = evaluate_stage6_jump_success(oneMetrics);
            oneMetrics.jumpFailedGates = strjoin(jumpGates, ", ");
        else
            oneMetrics.scenarioPassed = scenarioSuccess(oneMetrics);
            oneMetrics.jumpFailedGates = "";
        end
        metricsCell{caseIndex} = oneMetrics;
        rows{caseIndex} = metricsRow(oneMetrics);
    end
end

metrics = vertcat(metricsCell{:});
T = cell2table(vertcat(rows{:}), 'VariableNames', {'caseIndex','label','seed', ...
    'success','jumpFailedGates','modeEnd','finish','fault','faultTime','clearanceMin','wallX', ...
    'rollMaxDeg','pitchMaxDeg','yawMaxDeg','rollPostDeg','yawPostDeg', ...
    'contactPeakN','peakPowerW','slipMax','slipMean','estVxErrMax', ...
    'triggerVxErr','legLenMinMargin','legLenSat','netPitchMomentDecel', ...
    'wheelTorqueMax','wheelMotorTorqueMax','wheelEnvelopePeak','faultType', ...
    'failureCause','countermeasure','errorMessage'});

if options.outputBaseName ~= ""
    assetDir = fullfile(rootDir, '..', 'docs', 'plan', 'assets');
    if ~exist(assetDir, 'dir')
        mkdir(assetDir);
    end
    writetable(T, fullfile(assetDir, options.outputBaseName + ".csv"));
    save(fullfile(assetDir, options.outputBaseName + ".mat"), 'T', 'metrics', 'cases', 'tEnd', '-v7.3');
end
end

function passed = scenarioSuccess(m)
if m.errorMessage ~= "" || m.faultOccurred
    passed = false;
    return;
end
if m.successMode == "drive"
    passed = m.modeEnd == 1;
else
    passed = evaluate_stage6_jump_success(m);
end
end

function row = metricsRow(m)
failureCause = string(m.failureCausePrimary);
countermeasure = string(m.countermeasureOwner);
if m.successMode == "jump"
    [failureCause, countermeasure] = classify_stage6_jump_failure(m, m.scenarioPassed);
end
row = {m.caseIndex, m.label, m.seed, m.scenarioPassed, m.jumpFailedGates, m.modeEnd, m.finishReached, ...
    m.faultOccurred, m.faultTime, m.minClearance, m.wallPeakX, ...
    m.maxAbsRollDeg, m.maxAbsPitchDeg, m.maxAbsYawDeg, ...
    m.maxAbsRollPostLandingDeg, m.maxAbsYawPostLandingDeviationDeg, ...
    m.peakSingleLegContactForce, m.peakPowerTotal, m.slipMaxAbs, m.slipMeanAbs, ...
    m.maxAbsEstVxError, m.jumpTriggerVxError, m.legLengthMinMargin, ...
    m.legLengthLimitSaturation, m.peakAbsNetPitchMomentDeceleration, ...
    m.maxAbsWheelTorque, m.maxAbsWheelMotorTorque, m.peakWheelEnvelopeRatio, ...
    m.faultType, failureCause, countermeasure, m.errorMessage};
end

function m = emptyMetricsForFailedCase(seed, scenario)
m = struct();
m.seed = seed;
m.scenario = scenario;
m.modeEnd = 0;
m.finishReached = false;
m.finishTime = NaN;
m.liftoffTime = NaN;
m.landingTime = NaN;
m.minClearance = NaN;
m.minClearanceFront = NaN;
m.minClearanceRear = NaN;
m.wallPeakX = NaN;
m.wallPeakFlightX = NaN;
m.peakPowerTotal = NaN;
m.bodyXEnd = NaN;
m.bodyHeightEnd = NaN;
m.bodyLateralEnd = NaN;
m.maxAbsRollDeg = NaN;
m.maxAbsPitchDeg = NaN;
m.maxAbsYawDeg = NaN;
m.maxAbsRollPostLandingDeg = NaN;
m.maxAbsYawPostLandingDeg = NaN;
m.initialYawDeg = NaN;
m.maxAbsYawPostLandingDeviationDeg = NaN;
m.rollEndDeg = NaN;
m.pitchEndDeg = NaN;
m.yawEndDeg = NaN;
m.jumpTriggerTime = NaN;
m.faultOccurred = false;
m.faultTime = NaN;
m.faultType = "simulation error";
m.maxAbsEstVxError = NaN;
m.maxAbsEstVzError = NaN;
m.maxAbsEstPitchErrorDeg = NaN;
m.maxAbsEstRollErrorDeg = NaN;
m.maxAbsEstYawErrorDeg = NaN;
m.maxAbsEstHeightError = NaN;
m.jumpTriggerVxTruth = NaN;
m.jumpTriggerVxEst = NaN;
m.jumpTriggerVxError = NaN;
m.jumpTriggerStepDistEst = NaN;
m.faultEstVxError = NaN;
m.faultEstPitchErrorDeg = NaN;
m.faultEstPitchDeg = NaN;
m.faultEstHeight = NaN;
m.legLengthMinMarginPerLeg = nan(4, 1);
m.legLengthMinMargin = NaN;
m.legLengthSaturationTimePerLeg = zeros(4, 1);
m.legLengthSaturationFractionPerLeg = zeros(4, 1);
m.legLengthFirstSaturationTimePerLeg = inf(4, 1);
m.legLengthFirstSaturationTime = Inf;
m.legLengthLimitSaturation = false;
m.legLengthLowerMinMarginPerLeg = nan(4, 1);
m.legLengthLowerMinMargin = NaN;
m.legLengthUpperMinMarginPerLeg = nan(4, 1);
m.legLengthUpperMinMargin = NaN;
m.legLengthLowerSaturationTimePerLeg = zeros(4, 1);
m.legLengthLowerFirstSaturationTimePerLeg = inf(4, 1);
m.legLengthLowerFirstSaturationTime = Inf;
m.legLengthLowerLimitSaturation = false;
m.legLengthLowerLoadSaturationTimePerLeg = zeros(4, 1);
m.legLengthLowerLoadFirstSaturationTimePerLeg = inf(4, 1);
m.legLengthLowerLoadFirstSaturationTime = Inf;
m.legLengthLowerLoadSaturation = false;
m.legLengthUpperSaturationTimePerLeg = zeros(4, 1);
m.legLengthUpperFirstSaturationTimePerLeg = inf(4, 1);
m.legLengthUpperFirstSaturationTime = Inf;
m.legLengthUpperLimitSaturation = false;
m.slipMaxAbs = NaN;
m.slipMeanAbs = NaN;
m.slipMaxAbsPreFault = NaN;
m.slipMeanAbsPreFault = NaN;
m.slipP95Abs = NaN;
m.slipMaxAbsPerLeg = nan(4, 1);
m.peakNormalForcePerLeg = nan(4, 1);
m.peakNormalForce = NaN;
m.peakResultantForcePerLeg = nan(4, 1);
m.peakSingleLegContactForce = NaN;
m.peakAbsNetPitchMoment = NaN;
m.peakAbsNetPitchMomentPreFault = NaN;
m.peakAbsNetPitchMomentDeceleration = NaN;
m.peakWheelTorquePerLeg = nan(4, 1);
m.maxAbsWheelTorque = NaN;
m.peakWheelMotorTorquePerLeg = nan(4, 1);
m.maxAbsWheelMotorTorque = NaN;
m.peakJointTorque = nan(4, 4);
m.peakJointPower = nan(4, 4);
m.peakWheelEnvelopeRatioPerLeg = nan(4, 1);
m.peakWheelEnvelopeRatio = NaN;
m.failureCausePrimary = "simulation error";
m.countermeasureOwner = "model/scenario setup";
m.estimatorFailureEvidence = false;
m.group = "unspecified";
m.magnitude = NaN;
m.units = "";
m.extra = struct();
end
