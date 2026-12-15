function analysis = plot_3d_actuator_envelope(results, outputFile, options)
%PLOT_3D_ACTUATOR_ENVELOPE Plot joint torque-speed trajectories on QDD envelopes.
%   RESULTS is a struct array of run_tachikoma_3d_mb results (or a single
%   result). Each joint column of the truth actuator logs is plotted as
%   |speed|-versus-|torque| operating points on top of the torque-speed
%   envelope of the A-4 (GIM8108-8) and A-2 (GIM6010-8) candidates. The
%   margin ratio is the maximum of |torque|/tauMax(|speed|) over all
%   operating points; values below 1 fit inside the envelope.

arguments
    results (1, :) struct
    outputFile (1, 1) string = ""
    options.speedLimit (1, 1) double = 45.0
end

jointNames = ["hipRoll", "hipPitch", "knee", "wheel"];
legNames = ["frontLeft", "frontRight", "rearLeft", "rearRight"];
candidates = [qddActuatorParams("GIM8108-8"), qddActuatorParams("GIM6010-8")];
candidateIds = ["GIM8108-8 (A-4)", "GIM6010-8 (A-2)"];

omegaGrid = linspace(0, options.speedLimit, 400);
envCurves = zeros(numel(candidates), numel(omegaGrid));
for c = 1:numel(candidates)
    for k = 1:numel(omegaGrid)
        envCurves(c, k) = qddTorqueEnvelope(candidates(c), omegaGrid(k));
    end
end

marginRatio = zeros(4, numel(candidates));
coverageRatio = zeros(4, numel(candidates));
peakTorque = zeros(4, 1);
peakSpeed = zeros(4, 1);
peakPower = zeros(4, 1);

fig = figure('Visible', 'off', 'Position', [60 60 1180 900]);
tiledlayout(4, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
legColors = lines(4);
for j = 1:4
    allSpeed = [];
    allTorque = [];
    for r = 1:numel(results)
        pm = results(r).phaseMetrics;
        speed = squeeze(pm.jointSpeed(:, j, :));
        torque = squeeze(pm.actuatorTorque(:, j, :));
        power = squeeze(pm.actuatorPower(:, j, :));
        sel = isfinite(speed) & isfinite(torque);
        allSpeed = [allSpeed, reshape(speed(sel), 1, [])]; %#ok<AGROW>
        allTorque = [allTorque, reshape(torque(sel), 1, [])]; %#ok<AGROW>
        peakPower(j) = max(peakPower(j), max(abs(power), [], 'all'));
    end
    peakTorque(j) = max(abs(allTorque));
    peakSpeed(j) = max(abs(allSpeed));
    for c = 1:numel(candidates)
        ax = nexttile((j - 1) * 2 + c);
        hold(ax, 'on');
        plot(ax, omegaGrid, envCurves(c, :), 'k-', 'LineWidth', 1.4);
        for r = 1:numel(results)
            pm = results(r).phaseMetrics;
            speed = squeeze(pm.jointSpeed(:, j, :));
            torque = squeeze(pm.actuatorTorque(:, j, :));
            for leg = 1:4
                sp = abs(squeeze(speed(leg, :))).';
                tq = abs(squeeze(torque(leg, :))).';
                sel = isfinite(sp) & isfinite(tq) & tq > 0.5;
                if nnz(sel) > 2000
                    idx = find(sel);
                    idx = idx(round(linspace(1, numel(idx), 2000)));
                    sel = false(size(sp));
                    sel(idx) = true;
                end
                scatter(ax, sp(sel), tq(sel), 2, legColors(leg, :), 'filled', ...
                    'MarkerFaceAlpha', 0.25);
            end
        end
        ratios = zeros(size(allTorque));
        for k = 1:numel(allTorque)
            ratios(k) = abs(allTorque(k)) / max(qddTorqueEnvelope(candidates(c), abs(allSpeed(k))), 1e-9);
        end
        marginRatio(j, c) = max(ratios);
        coverageRatio(j, c) = nnz(ratios <= 1.0) / max(numel(ratios), 1);
        xlim(ax, [0, options.speedLimit]);
        ylim(ax, [0, 1.05 * max(candidates(1).peakTorque, peakTorque(j) + 1)]);
        grid(ax, 'on');
        title(ax, sprintf('%s on %s  margin=%.2f', jointNames(j), candidateIds(c), marginRatio(j, c)), ...
            'Interpreter', 'none');
        xlabel(ax, '|speed| [rad/s]');
        ylabel(ax, '|torque| [N m]');
    end
end
legEntries = arrayfun(@(l) sprintf('leg %d %s', l, legNames(l)), 1:4, 'UniformOutput', false);
lg = legend(ax, legEntries, 'Orientation', 'horizontal');
lg.Layout.Tile = 'south';

if strlength(outputFile) > 0
    outDir = fileparts(outputFile);
    if strlength(outDir) > 0 && ~isfolder(outDir)
        mkdir(outDir);
    end
    exportgraphics(fig, outputFile, 'Resolution', 150);
end
close(fig);

analysis = struct();
analysis.jointNames = jointNames;
analysis.candidateIds = candidateIds;
analysis.marginRatio = marginRatio;
analysis.coverageRatio = coverageRatio;
analysis.peakTorque = peakTorque;
analysis.peakSpeed = peakSpeed;
analysis.peakPower = peakPower;
analysis.fitA4 = marginRatio(:, 1) < 1.0;
analysis.fitA2 = marginRatio(:, 2) < 1.0;
fprintf('Envelope margin ratio (|torque|/tauMax, <1 fits):\\n');
fprintf('%-10s %8s %8s %10s %10s %8s\n', 'joint', 'A-4', 'A-2', 'peakTau', 'peakSpeed', 'peakPow');
for j = 1:4
    fprintf('%-10s %8.2f %8.2f %8.1f Nm %8.1f r/s %7.1f W\n', jointNames(j), ...
        marginRatio(j, 1), marginRatio(j, 2), peakTorque(j), peakSpeed(j), peakPower(j));
end
end
