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
