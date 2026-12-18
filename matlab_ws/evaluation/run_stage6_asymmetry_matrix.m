function [Tasym, metrics, Tboundary] = run_stage6_asymmetry_matrix(options)
%RUN_STAGE6_ASYMMETRY_MATRIX Scan Stage-6 asymmetric jump disturbances.
%   Cases cover oblique step approaches, initial-roll one-leg-first contact,
%   lateral pushes before liftoff and during flight, and lateral CoM offset.
%   The default flight push starts after the nominal noise-seed liftoff
%   interval (3.24--3.27 s) and ends before nominal landing.
%   Magnitudes are intentionally spaced as a coarse boundary scan; final
%   pass/fail boundaries are interpreted together with noise-seed sweeps.

arguments
    options.seeds (1, :) double = 1
    options.tEnd (1, 1) double = 6.0
    options.chunkSize (1, 1) double = 6
    options.obliqueAnglesDeg (1, :) double = [5, 10, 15]
    options.initialRollAnglesDeg (1, :) double = [1, 2, 3, 4, 5, 6]
    options.comOffsetsM (1, :) double = [0.002, 0.005, 0.01, 0.02, 0.03]
    options.prePushMagnitudesN (1, :) double = [1, 2, 3, 5, 10, 20, 30]
    options.flightPushMagnitudesN (1, :) double = [1, 2, 3, 5, 10, 20, 30]
    options.outputBaseName string = "stage6_asymmetry_matrix"
    options.prePushTime (1, 2) double = [2.55, 2.95]
    options.flightPushTime (1, 2) double = [3.30, 3.55]
    options.reuseMetrics = []
end

caseList = struct('seed', {}, 'label', {}, 'successMode', {}, 'scenario', {}, ...
    'group', {}, 'magnitude', {}, 'units', {});
caseIndex = 0;
for seed = options.seeds
    [caseList, caseIndex] = addCase(caseList, caseIndex, seed, "baseline", 0, "", struct());
    for angle = options.obliqueAnglesDeg
        scenario = struct('initialYawDeg', angle);
        [caseList, caseIndex] = addCase(caseList, caseIndex, seed, "oblique_step", angle, "deg", scenario);
    end
    for angle = options.initialRollAnglesDeg
        scenario = struct('initialRollDeg', angle);
        [caseList, caseIndex] = addCase(caseList, caseIndex, seed, "initial_roll", angle, "deg", scenario);
    end
    for offset = options.comOffsetsM
        scenario = struct('comOffsetRobot', [0.0, offset, 0.0]);
        [caseList, caseIndex] = addCase(caseList, caseIndex, seed, "lateral_com_offset", offset, "m", scenario);
    end
    for force = options.prePushMagnitudesN
        scenario = struct('disturbance', struct( ...
            'forceStart', options.prePushTime(1), 'forceEnd', options.prePushTime(2), ...
            'forceRobot', [0.0, force, 0.0], 'pulseShape', 1.0));
        [caseList, caseIndex] = addCase(caseList, caseIndex, seed, "push_before_liftoff", force, "N", scenario);
    end
    for force = options.flightPushMagnitudesN
        scenario = struct('disturbance', struct( ...
            'forceStart', options.flightPushTime(1), 'forceEnd', options.flightPushTime(2), ...
            'forceRobot', [0.0, force, 0.0], 'pulseShape', 1.0));
        [caseList, caseIndex] = addCase(caseList, caseIndex, seed, "push_during_flight", force, "N", scenario);
    end
end

if isempty(options.reuseMetrics)
    [~, metrics] = run_stage6_parsim_cases(caseList, options.tEnd, ...
        chunkSize=options.chunkSize);
else
    metrics = options.reuseMetrics;
end

rows = cell(numel(metrics), 1);
for k = 1:numel(metrics)
    m = metrics(k);
    [jumpPassed, jumpGates] = evaluate_stage6_jump_success(m);
    [failureCause, countermeasure] = classify_stage6_jump_failure(m, jumpPassed);
    rows{k} = {m.caseIndex, m.label, m.seed, m.group, m.magnitude, m.units, ...
        jumpPassed, strjoin(jumpGates, ", "), m.modeEnd, m.finishReached, m.faultOccurred, m.faultTime, ...
        m.faultType, m.minClearance, m.wallPeakX, m.maxAbsRollDeg, m.maxAbsPitchDeg, m.maxAbsYawDeg, ...
        m.maxAbsRollPostLandingDeg, m.maxAbsYawPostLandingDeviationDeg, ...
        m.peakSingleLegContactForce, m.peakPowerTotal, m.slipMaxAbs, ...
        m.maxAbsEstVxError, m.jumpTriggerVxError, m.legLengthMinMargin, ...
        m.legLengthLowerLoadSaturation, m.legLengthLowerLoadFirstSaturationTime, ...
        failureCause, countermeasure, m.errorMessage};
end
Tasym = cell2table(vertcat(rows{:}), 'VariableNames', {'caseIndex','label','seed', ...
    'group','magnitude','units','success','jumpFailedGates','modeEnd','finish','fault','faultTime', ...
    'faultType','clearanceMin','wallX','rollMaxDeg','pitchMaxDeg','yawMaxDeg', ...
    'rollPostDeg','yawPostDeg','contactPeakN','peakPowerW','slipMax', ...
    'estVxErrMax','triggerVxErr','legLenMinMargin','legLenLoadSat', ...
    'legLenFirstSatTime','failureCause','countermeasure','errorMessage'});

Tboundary = summarizeBoundaries(Tasym);
if options.outputBaseName ~= ""
    rootDir = resolve_tachikoma_matlab_ws();
    assetDir = fullfile(rootDir, '..', 'docs', 'plan', 'assets');
    if ~exist(assetDir, 'dir')
        mkdir(assetDir);
    end
    writetable(Tasym, fullfile(assetDir, options.outputBaseName + ".csv"));
    writetable(Tboundary, fullfile(assetDir, options.outputBaseName + "_boundary.csv"));
    save(fullfile(assetDir, options.outputBaseName + ".mat"), 'Tasym', 'Tboundary', 'metrics', 'caseList', '-v7.3');
end
end

function [caseList, caseIndex] = addCase(caseList, caseIndex, seed, group, magnitude, units, scenario)
caseIndex = caseIndex + 1;
caseList(caseIndex).seed = seed;
if magnitude == 0 || isnan(magnitude)
    magnitudeText = "base";
else
    magnitudeText = strrep(sprintf('%g', magnitude), '.', 'p');
end
caseList(caseIndex).label = sprintf('%s_%s_seed%02d', group, magnitudeText, seed);
caseList(caseIndex).successMode = "jump";
caseList(caseIndex).scenario = scenario;
caseList(caseIndex).group = group;
caseList(caseIndex).magnitude = magnitude;
caseList(caseIndex).units = units;
end

function Tboundary = summarizeBoundaries(Tasym)
groups = unique(Tasym.group, 'stable');
rows = cell(numel(groups), 1);
for k = 1:numel(groups)
    subset = Tasym(Tasym.group == groups(k), :);
    nonBase = subset(subset.magnitude ~= 0 | groups(k) == "baseline", :);
    pass = nonBase(nonBase.success, :);
    fail = nonBase(~nonBase.success, :);
    maxPass = NaN;
    minFail = NaN;
    if ~isempty(pass)
        maxPass = max(pass.magnitude);
    end
    if ~isempty(fail)
        minFail = min(fail.magnitude);
    end
    rows{k} = {groups(k), height(subset), sum(subset.success), maxPass, minFail};
end
Tboundary = cell2table(vertcat(rows{:}), 'VariableNames', {'group','cases','successes', ...
    'maxPassMagnitude','minFailMagnitude'});
end
