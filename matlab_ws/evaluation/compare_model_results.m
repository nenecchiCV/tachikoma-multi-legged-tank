function comparison = compare_model_results(results, labels, outputDir)
%COMPARE_MODEL_RESULTS Compare step-jump logs in the common result schema.
%   RESULTS is a struct array or cell array of raw/normalized results. The
%   first entry is the regression reference. CSV, Markdown, and overlay plots
%   are written when OUTPUTDIR is supplied.

if iscell(results)
    rawResults = results;
else
    rawResults = arrayfun(@(x) x, results, 'UniformOutput', false);
end
if nargin < 2 || isempty(labels)
    labels = "model" + (1:numel(rawResults));
end
labels = string(labels);
if nargin < 3
    outputDir = "";
end
n = numel(rawResults);
common = cell(1, n);
ev = cell(1, n);
rows = cell(n, 1);
for k = 1:n
    common{k} = normalize_step_jump_result(rawResults{k}, labels(k));
    ev{k} = evaluate_step_jump(rawResults{k});
    rows{k} = table(common{k}.modelName, common{k}.seed, ev{k}.success, ...
        ev{k}.liftoffTime, ev{k}.landingTime, ev{k}.finishTime, ...
        ev{k}.clearanceMargin, max(common{k}.truth.bodyPositionXZ(2, :)), ...
        ev{k}.wallPeak, max(ev{k}.peakLegPower), ev{k}.rmseZ, ...
        'VariableNames', {'model','seed','success','liftoff_s','landing_s','finish_s', ...
        'clearance_m','maxBodyZ_m','wallPeak_N','peakPairPower_W','rmseZ_m'});
end
metrics = vertcat(rows{:});

tol = step_jump_regression_tolerances();
refTime = common{1}.time;
signalNames = {'bodyPositionXZ','bodyPitch','footX','footZ','legPower'};
deltaRows = {};
for k = 2:n
    for s = 1:numel(signalNames)
        a0 = common{1}.truth.(signalNames{s});
        b = interp1(common{k}.time, common{k}.truth.(signalNames{s}).', refTime, 'linear', 'extrap').';
        nCol = min(size(a0, 2), size(b, 2));
        a = a0(:, 1:nCol);
        b = b(:, 1:nCol);
        deltaRows(end+1,:) = {common{k}.modelName, signalNames{s}, max(abs(b - a), [], 'all'), ...
            sqrt(mean((b - a).^2, 'all'))}; %#ok<AGROW>
    end
    deltaRows(end+1,:) = {common{k}.modelName, 'liftoffTime', abs(ev{k}.liftoffTime - ev{1}.liftoffTime), NaN};
    deltaRows(end+1,:) = {common{k}.modelName, 'landingTime', abs(ev{k}.landingTime - ev{1}.landingTime), NaN};
    deltaRows(end+1,:) = {common{k}.modelName, 'maxBodyZ', abs(max(common{k}.truth.bodyPositionXZ(2,:)) - max(common{1}.truth.bodyPositionXZ(2,:))), NaN};
end
if isempty(deltaRows)
    deltas = table();
else
    deltas = cell2table(deltaRows, 'VariableNames', {'model','signal','maxAbsDelta','rmseDelta'});
end

% Apply the metric tolerances against the first (reference) entry.
checkRows = {};
for k = 2:n
    r = metrics(1, :);
    c = metrics(k, :);
    checkRows(end+1,:) = {common{k}.modelName, 'success', double(c.success), double(r.success), c.success || ~r.success}; %#ok<AGROW>
    checkRows(end+1,:) = {common{k}.modelName, 'liftoff_s', c.liftoff_s, r.liftoff_s, abs(c.liftoff_s - r.liftoff_s) <= tol.eventTimeAbs}; %#ok<AGROW>
    checkRows(end+1,:) = {common{k}.modelName, 'landing_s', c.landing_s, r.landing_s, abs(c.landing_s - r.landing_s) <= tol.eventTimeAbs}; %#ok<AGROW>
    checkRows(end+1,:) = {common{k}.modelName, 'finish_s', c.finish_s, r.finish_s, abs(c.finish_s - r.finish_s) <= tol.eventTimeAbs}; %#ok<AGROW>
    checkRows(end+1,:) = {common{k}.modelName, 'maxBodyZ_m', c.maxBodyZ_m, r.maxBodyZ_m, abs(c.maxBodyZ_m - r.maxBodyZ_m) <= tol.maxBodyHeightRel * abs(r.maxBodyZ_m)}; %#ok<AGROW>
    checkRows(end+1,:) = {common{k}.modelName, 'clearance_m', c.clearance_m, r.clearance_m, c.clearance_m >= r.clearance_m - tol.clearanceMarginAbs}; %#ok<AGROW>
    checkRows(end+1,:) = {common{k}.modelName, 'wallPeak_N', c.wallPeak_N, r.wallPeak_N, abs(c.wallPeak_N - r.wallPeak_N) <= tol.wallPeakAbs}; %#ok<AGROW>
    checkRows(end+1,:) = {common{k}.modelName, 'peakPairPower_W', c.peakPairPower_W, r.peakPairPower_W, abs(c.peakPairPower_W - r.peakPairPower_W) <= tol.peakPowerRel * abs(r.peakPairPower_W)}; %#ok<AGROW>
    checkRows(end+1,:) = {common{k}.modelName, 'rmseZ_m', c.rmseZ_m, r.rmseZ_m, abs(c.rmseZ_m - r.rmseZ_m) <= tol.rmseZAbs}; %#ok<AGROW>
end
if isempty(checkRows)
    checks = table();
    passed = true;
else
    checks = cell2table(checkRows, 'VariableNames', {'model','metric','value','reference','withinTolerance'});
    passed = all(checks.withinTolerance);
end

fig = figure('Visible', 'off', 'Color', 'w');
tiledlayout(fig, 2, 1);
nexttile; hold on; grid on;
for k = 1:n
    plot(common{k}.time, common{k}.truth.bodyPositionXZ(2, :), 'DisplayName', char(labels(k)));
end
ylabel('body z (m)'); legend('Location', 'best');
nexttile; hold on; grid on;
for k = 1:n
    plot(common{k}.time, common{k}.truth.footZ(1, :), 'DisplayName', char(labels(k)) + " front");
    plot(common{k}.time, common{k}.truth.footZ(2, :), '--', 'DisplayName', char(labels(k)) + " rear");
end
xlabel('time (s)'); ylabel('foot z (m)'); legend('Location', 'best');

comparison = struct('metrics', metrics, 'deltas', deltas, 'tolerances', tol, ...
    'checks', checks, 'passed', passed, ...
    'common', {common}, 'evaluations', {ev}, 'figure', fig);
if strlength(outputDir) > 0
    if ~isfolder(outputDir), mkdir(outputDir); end
    csvPath = fullfile(outputDir, 'step_jump_model_comparison.csv');
    mdPath = fullfile(outputDir, 'step_jump_model_comparison.md');
    pngPath = fullfile(outputDir, 'step_jump_model_comparison.png');
    writetable(metrics, csvPath);
    writeMarkdownTable(metrics, mdPath);
    exportgraphics(fig, pngPath, 'Resolution', 160);
    comparison.csvPath = csvPath;
    comparison.markdownPath = mdPath;
    comparison.pngPath = pngPath;
end
end

function writeMarkdownTable(T, filePath)
fid = fopen(filePath, 'w');
assert(fid >= 0, 'Could not open %s', filePath);
varNames = T.Properties.VariableNames;
fprintf(fid, '| %s |\n', strjoin(varNames, ' | '));
fprintf(fid, '|%s|\n', repmat('---|', 1, numel(varNames)));
for row = 1:height(T)
    values = cell(1, numel(varNames));
    for col = 1:numel(varNames)
        value = T{row, col};
        if isnumeric(value) || islogical(value)
            values{col} = num2str(value, '%.6g');
        else
            values{col} = char(string(value));
        end
    end
    fprintf(fid, '| %s |\n', strjoin(values, ' | '));
end
fclose(fid);
end
