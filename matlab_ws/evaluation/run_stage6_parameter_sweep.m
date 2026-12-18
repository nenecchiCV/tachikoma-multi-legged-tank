function [Tsweep, metrics, Tsummary] = run_stage6_parameter_sweep(options)
%RUN_STAGE6_PARAMETER_SWEEP Run the Stage-6 seed/parameter robustness scan.
%   The scan is intentionally small enough for repeated Stage-6 use, while
%   covering the Issue-#21 axes: measurement seeds 1..20, step height,
%   contact friction, total mass, leg-actuator variant, and actuator-friction
%   scale. Cases execute through the reusable parsim campaign runner, so the
%   same case definition can be reused by the later Monte Carlo epic.

arguments
    options.noiseSeeds (1, :) double = 1:20
    options.variantSeeds (1, :) double = 1:5
    options.tEnd (1, 1) double = 6.0
    options.chunkSize (1, 1) double = 8
    options.outputBaseName string = "stage6_parameter_sweep"
    options.includeNoiseScan (1, 1) logical = true
    options.includeVariantScan (1, 1) logical = true
    options.reuseMetrics = []
end

caseList = struct('seed', {}, 'label', {}, 'successMode', {}, 'scenario', {}, ...
    'group', {}, 'magnitude', {}, 'units', {});
caseIndex = 0;

if options.includeNoiseScan
    for seed = options.noiseSeeds
        [caseList, caseIndex] = addCase(caseList, caseIndex, seed, ...
            "noise_seed", seed, "seed", struct(), sprintf('noise_seed%02d', seed));
    end
end

if options.includeVariantScan
    variantSpecs = sweepVariants();
    for seed = options.variantSeeds
        for v = 1:numel(variantSpecs)
            spec = variantSpecs(v);
            label = sprintf('%s_seed%02d', spec.label, seed);
            [caseList, caseIndex] = addCase(caseList, caseIndex, seed, ...
                spec.group, spec.magnitude, spec.units, spec.scenario, label);
        end
    end
end

if isempty(options.reuseMetrics)
    [Tcommon, metrics] = run_stage6_parsim_cases(caseList, options.tEnd, ...
        chunkSize=options.chunkSize, outputBaseName="");
else
    metrics = options.reuseMetrics;
    Tcommon = table();
end

rows = cell(numel(metrics), 1);
for k = 1:numel(metrics)
    m = metrics(k);
    [jumpPassed, jumpGates] = evaluate_stage6_jump_success(m);
    [failureCause, countermeasure] = classify_stage6_jump_failure(m, jumpPassed);
    rows{k} = {m.caseIndex, m.label, m.seed, m.group, m.magnitude, m.units, ...
        jumpPassed, strjoin(jumpGates, ", "), m.modeEnd, m.finishReached, m.faultOccurred, m.faultTime, ...
        m.faultType, m.minClearance, m.wallPeakX, ...
        m.maxAbsRollPostLandingDeg, m.maxAbsYawPostLandingDeviationDeg, ...
        m.bodyHeightEnd, m.rollEndDeg, m.pitchEndDeg, ...
        m.peakSingleLegContactForce, m.peakPowerTotal, m.slipMaxAbs, m.slipMeanAbs, ...
        m.maxAbsEstVxError, m.jumpTriggerVxError, m.legLengthMinMargin, ...
        m.legLengthLowerLoadSaturation, failureCause, countermeasure, m.errorMessage};
end
Tsweep = cell2table(vertcat(rows{:}), 'VariableNames', {'caseIndex','label','seed', ...
    'group','magnitude','units','success','jumpFailedGates','modeEnd','finish','fault','faultTime', ...
    'faultType','clearanceMin','wallX','rollPostDeg','yawPostDeviationDeg', ...
    'bodyHeightEnd','rollEndDeg','pitchEndDeg','contactPeakN','peakPowerW', ...
    'slipMax','slipMean','estVxErrMax','triggerVxErr','legLenMinMargin', ...
    'legLenLoadSat','failureCause','countermeasure','errorMessage'});

Tsummary = summarizeSweep(Tsweep);

if options.outputBaseName ~= ""
    rootDir = resolve_tachikoma_matlab_ws();
    assetDir = fullfile(rootDir, '..', 'docs', 'plan', 'assets');
    if ~exist(assetDir, 'dir')
        mkdir(assetDir);
    end
    writetable(Tsweep, fullfile(assetDir, options.outputBaseName + ".csv"));
    writetable(Tsummary, fullfile(assetDir, options.outputBaseName + "_summary.csv"));
    save(fullfile(assetDir, options.outputBaseName + ".mat"), ...
        'Tsweep', 'Tsummary', 'Tcommon', 'metrics', 'caseList', '-v7.3');
    makeSweepFigure(Tsweep, Tsummary, fullfile(assetDir, options.outputBaseName + ".png"));
end
end

function variants = sweepVariants()
variants = struct('group', {}, 'magnitude', {}, 'units', {}, 'scenario', {}, 'label', {});
variants(end+1) = makeVariant("step_height", 0.35, "m", struct('stepHeight', 0.35), "step035");
variants(end+1) = makeVariant("step_height", 0.40, "m", struct('stepHeight', 0.40), "step040");
variants(end+1) = makeVariant("friction", 0.50, "coefficient", struct('contactFrictionCoefficient', 0.50), "fric050");
variants(end+1) = makeVariant("friction", 0.75, "coefficient", struct('contactFrictionCoefficient', 0.75), "fric075");
variants(end+1) = makeVariant("friction", 1.00, "coefficient", struct('contactFrictionCoefficient', 1.00), "fric100");
variants(end+1) = makeVariant("mass", 0.90, "scale", struct('massScale', 0.90), "mass090");
variants(end+1) = makeVariant("mass", 1.00, "scale", struct('massScale', 1.00), "mass100");
variants(end+1) = makeVariant("mass", 1.10, "scale", struct('massScale', 1.10), "mass110");
variants(end+1) = makeVariant("leg_actuator", 1, "A-4/A-2", struct('legActuatorVariant', "A-4"), "legA4");
variants(end+1) = makeVariant("leg_actuator", 2, "A-4/A-2", struct('legActuatorVariant', "A-2"), "legA2");
variants(end+1) = makeVariant("actuator_friction", 0.5, "scale", struct('actuatorFrictionScale', 0.5), "afric050");
variants(end+1) = makeVariant("actuator_friction", 1.0, "scale", struct('actuatorFrictionScale', 1.0), "afric100");
variants(end+1) = makeVariant("actuator_friction", 2.0, "scale", struct('actuatorFrictionScale', 2.0), "afric200");
end

function v = makeVariant(group, magnitude, units, scenario, label)
v = struct('group', group, 'magnitude', magnitude, 'units', units, ...
    'scenario', scenario, 'label', label);
end

function [caseList, caseIndex] = addCase(caseList, caseIndex, seed, group, magnitude, units, scenario, label)
caseIndex = caseIndex + 1;
caseList(caseIndex).seed = seed;
caseList(caseIndex).label = label;
caseList(caseIndex).successMode = "jump";
caseList(caseIndex).scenario = scenario;
caseList(caseIndex).group = group;
caseList(caseIndex).magnitude = magnitude;
caseList(caseIndex).units = units;
end

function Tsummary = summarizeSweep(Tsweep)
keys = unique(Tsweep(:, {'group','magnitude','units'}), 'rows', 'stable');
rows = cell(height(keys), 1);
for k = 1:height(keys)
    subset = Tsweep(Tsweep.group == keys.group(k) & ...
        ((isnan(Tsweep.magnitude) & isnan(keys.magnitude(k))) | Tsweep.magnitude == keys.magnitude(k)), :);
    rows{k} = {keys.group(k), keys.magnitude(k), keys.units(k), height(subset), ...
        sum(subset.success), mean(subset.success), min(subset.clearanceMin), ...
        median(subset.clearanceMin, 'omitnan'), max(subset.contactPeakN), ...
        max(subset.peakPowerW), max(subset.slipMax), sum(subset.fault)};
end
Tsummary = cell2table(vertcat(rows{:}), 'VariableNames', {'group','magnitude','units', ...
    'cases','successes','successRate','clearanceMinWorst','clearanceMinMedian', ...
    'contactPeakMaxN','powerPeakMaxW','slipMaxWorst','faults'});
end

function makeSweepFigure(Tsweep, Tsummary, filePath)
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1420 820]);
layout = tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile(layout);
variantRows = Tsummary.group ~= "noise_seed";
labels = orderedSweepCategorical(sweepAxisLabels(Tsummary.group(variantRows), Tsummary.magnitude(variantRows)));
rates = 100 * Tsummary.successRate(variantRows);
bar(labels, rates);
ylabel('success rate [%]');
ylim([0 105]);
grid on;
title('parameter-variant success rate (5 seeds each)');

nexttile(layout);
plotGroupScatter(Tsweep, 'clearanceMin', 'minimum clearance [m]');
title('clearance distribution');

nexttile(layout);
plotGroupScatter(Tsweep, 'contactPeakN', 'peak single-leg contact force [N]');
title('contact-force distribution');

nexttile(layout);
plotGroupScatter(Tsweep, 'peakPowerW', 'peak total mechanical power [W]');
title('power distribution');

exportgraphics(fig, filePath, 'Resolution', 180);
close(fig);
end

function labels = sweepAxisLabels(groups, magnitudes)
labels = strings(numel(groups), 1);
for k = 1:numel(groups)
    switch groups(k)
        case "step_height"
            labels(k) = "step " + string(magnitudes(k));
        case "friction"
            labels(k) = "mu " + string(magnitudes(k));
        case "mass"
            labels(k) = "mass x" + string(magnitudes(k));
        case "leg_actuator"
            actuatorNames = ["A-4", "A-2"];
            labels(k) = "leg " + actuatorNames(magnitudes(k));
        case "actuator_friction"
            labels(k) = "act friction x" + string(magnitudes(k));
        otherwise
            labels(k) = groups(k) + "=" + string(magnitudes(k));
    end
end
end


function cats = orderedSweepCategorical(labels)
values = cellstr(unique(labels, 'stable'));
cats = categorical(cellstr(labels), values);
end

function plotGroupScatter(Tsweep, variable, ylabelText)
variant = Tsweep(Tsweep.group ~= "noise_seed", :);
labels = sweepAxisLabels(variant.group, variant.magnitude);
groups = orderedSweepCategorical(labels);
x = double(groups);
jitter = 0.055 * (variant.seed - 3.0);
pass = variant.success;
fail = ~variant.success;
hold on;
scatter(x(pass) + jitter(pass), variant.(variable)(pass), 20, [0.05 0.35 0.75], 'filled');
scatter(x(fail) + jitter(fail), variant.(variable)(fail), 22, [0.75 0.15 0.10], 'filled');
hold off;
ax = gca;
ax.XTick = 1:max(x);
ax.XTickLabel = cellstr(categories(groups));
ax.XTickLabelRotation = 35;
ylabel(ylabelText);
grid on;
if any(pass) && any(fail)
    legend({'pass','fail'}, 'Location', 'best');
end
end
