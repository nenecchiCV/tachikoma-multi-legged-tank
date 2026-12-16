function analysis = plot_3d_actuator_envelope(results, outputFile, options)
%PLOT_3D_ACTUATOR_ENVELOPE Plot joint torque-speed trajectories on QDD envelopes.
%   RESULTS is a struct array of run_tachikoma_3d_mb results (or a single
%   result). Direct actuator-coordinate encoder speeds and pre-friction motor torques
%   reconstructed from realized output torque are plotted on top of the A-4
%   (GIM8108-8) and A-2 (GIM6010-8) quasi-static torque-speed envelopes.
%
%   Fit criterion: the quasi-static envelope is a steady-state capability
%   curve, while the plant model includes a finite actuator response time.
%   Therefore short impact/response excursions outside the instantaneous
%   envelope are reported but are not treated as automatic hardware failures.
%   A candidate fits when (1) peak reconstructed motor torque is within the
%   derated peak torque, (2) whole-run RMS motor torque is within the
%   continuous torque rating, and (3) the 95th-percentile loaded speed (speed
%   at samples with |motor torque| >= speedTorqueFloor) is within no-load
%   speed. In addition, the longest continuous significant-torque excursion
%   outside the quasi-static envelope must be within maxLagTime. This separates
%   actuator sizing from passive high-speed backdrive while still treating
%   multi-response-time violations as hardware risk.

arguments
    results (1, :) struct
    outputFile (1, 1) string = ""
    options.speedLimit (1, 1) double = 45.0
    options.torqueFloor (1, 1) double = 0.5
    options.speedTorqueFloor (1, 1) double = 0.1
    options.maxLagTime (1, 1) double = 0.010
    options.relativeTolerance (1, 1) double = 0.02
end

jointNames = ["hipRoll", "hipPitch", "knee", "wheel"];
legNames = ["frontLeft", "frontRight", "rearLeft", "rearRight"];
candidates = [qddActuatorParams("GIM8108-8"), qddActuatorParams("GIM6010-8")];
candidateIds = ["GIM8108-8 (A-4)", "GIM6010-8 (A-2)"];

marginRatio = nan(4, numel(candidates));
demandMarginRatio = nan(4, numel(candidates));
coverageRatio = nan(4, numel(candidates));
outsideTotalTime = nan(4, numel(candidates));
outsideMaxRun = nan(4, numel(candidates));
outsidePeakTorque = zeros(4, numel(candidates));
outsidePeakSpeed = zeros(4, numel(candidates));
peakTorque = zeros(4, 1);
peakSpeed = zeros(4, 1);
peakPower = zeros(4, 1);
peakMotorPower = zeros(4, 1);
peakMotorMotoringPower = zeros(4, 1);
peakMotorBrakingPower = zeros(4, 1);
peakMotoringPower = zeros(4, 1);
peakBrakingPower = zeros(4, 1);
peakCommandTorque = zeros(4, 1);
peakMotorTorque = zeros(4, 1);
rmsMotorTorque = zeros(4, 1);
loadedSpeedP95 = zeros(4, 1);
sampleCount = zeros(4, 1);

channelData = cell(4, 1);
for j = 1:4
    entries = struct('time', {}, 'speed', {}, 'torque', {}, 'motorTorque', {}, 'command', {}, 'power', {});
    for r = 1:numel(results)
        if isfield(results(r), 'phaseMetrics')
            pm = results(r).phaseMetrics;
        else
            pm = results(r);
        end
        for leg = 1:4
            speed = squeeze(pm.jointSpeed(leg, j, :)).';
            torque = squeeze(pm.actuatorTorque(leg, j, :)).';
            power = squeeze(pm.actuatorPower(leg, j, :)).';
            if isfield(pm, 'actuatorTorqueCmd')
                command = squeeze(pm.actuatorTorqueCmd(leg, j, :)).';
            else
                command = nan(size(torque));
            end
            if isfield(pm, 'actuatorMotorTorque')
                motorTorque = squeeze(pm.actuatorMotorTorque(leg, j, :)).';
            else
                motorTorque = torque;
            end
            entries(end + 1) = struct('time', pm.channels.time, 'speed', speed, ...
                'torque', torque, 'motorTorque', motorTorque, ...
                'command', command, 'power', power); %#ok<AGROW>
        end
    end
    channelData{j} = entries;

    allSpeed = [entries.speed];
    allTorque = [entries.torque];
    allMotorTorque = [entries.motorTorque];
    allCommand = [entries.command];
    allPower = [entries.power];
    valid = isfinite(allSpeed) & isfinite(allTorque);
    peakTorque(j) = max(abs(allTorque(valid)));
    peakSpeed(j) = max(abs(allSpeed(valid)));
    peakPower(j) = max(abs(allPower(valid)));
    if any(valid & allPower > 0)
        peakMotoringPower(j) = max(allPower(valid & allPower > 0));
    end
    if any(valid & allPower < 0)
        peakBrakingPower(j) = max(-allPower(valid & allPower < 0));
    end
    validCmd = isfinite(allCommand);
    if any(validCmd)
        peakCommandTorque(j) = max(abs(allCommand(validCmd)));
    end
    validMotor = isfinite(allSpeed) & isfinite(allMotorTorque);
    if any(validMotor)
        peakMotorTorque(j) = max(abs(allMotorTorque(validMotor)));
        rmsMotorTorque(j) = rms(allMotorTorque(validMotor));
        motorPower = allMotorTorque .* allSpeed;
        peakMotorPower(j) = max(abs(motorPower(validMotor)));
        if any(validMotor & motorPower > 0)
            peakMotorMotoringPower(j) = max(motorPower(validMotor & motorPower > 0));
        end
        if any(validMotor & motorPower < 0)
            peakMotorBrakingPower(j) = max(-motorPower(validMotor & motorPower < 0));
        end
        loaded = validMotor & abs(allMotorTorque) >= options.speedTorqueFloor;
        if any(loaded)
            loadedSpeedP95(j) = prctile(abs(allSpeed(loaded)), 95);
        end
    end

    for c = 1:numel(candidates)
        ratios = [];
        demandRatios = [];
        insideCount = 0;
        significantCount = 0;
        totalOutside = 0.0;
        maxRun = 0.0;
        for k = 1:numel(entries)
            time = entries(k).time(:).';
            sp = entries(k).speed;
            tq = entries(k).motorTorque;
            cmd = entries(k).command;
            finite = isfinite(sp) & isfinite(tq) & isfinite(time);
            significant = finite & abs(tq) >= options.torqueFloor;
            significantCount = significantCount + nnz(significant);
            env = envelopeVector(candidates(c), sp);
            ratio = torqueEnvelopeRatio(tq, env, options.torqueFloor);
            outside = significant & abs(tq) > env * (1 + options.relativeTolerance);
            insideCount = insideCount + nnz(significant & ~outside);
            ratios = [ratios, ratio(significant)]; %#ok<AGROW>
            [runTotal, runMax] = outsideDuration(time, outside);
            totalOutside = totalOutside + runTotal;
            maxRun = max(maxRun, runMax);
            if any(outside)
                outsidePeakTorque(j, c) = max(outsidePeakTorque(j, c), max(abs(tq(outside))));
                outsidePeakSpeed(j, c) = max(outsidePeakSpeed(j, c), max(abs(sp(outside))));
            end

            cmdFinite = finite & isfinite(cmd) & abs(cmd) >= options.torqueFloor;
            cmdRatio = torqueEnvelopeRatio(cmd, env, options.torqueFloor);
            demandRatios = [demandRatios, cmdRatio(cmdFinite)]; %#ok<AGROW>
        end
        if ~isempty(ratios)
            marginRatio(j, c) = max(ratios);
            coverageRatio(j, c) = insideCount / max(significantCount, 1);
        else
            marginRatio(j, c) = 0.0;
            coverageRatio(j, c) = 1.0;
        end
        if ~isempty(demandRatios)
            demandMarginRatio(j, c) = max(demandRatios);
        else
            demandMarginRatio(j, c) = 0.0;
        end
        outsideTotalTime(j, c) = totalOutside;
        outsideMaxRun(j, c) = maxRun;
    end
    sampleCount(j) = sum(arrayfun(@(e) nnz(isfinite(e.speed) & isfinite(e.torque)), entries));
end

fitMatrix = false(4, numel(candidates));
for j = 1:4
    for c = 1:numel(candidates)
        fitMatrix(j, c) = peakMotorTorque(j) <= candidates(c).peakTorque * candidates(c).voltageDerating * (1 + options.relativeTolerance) && ...
            rmsMotorTorque(j) <= candidates(c).continuousTorque * (1 + options.relativeTolerance) && ...
            loadedSpeedP95(j) <= candidates(c).noLoadSpeed * (1 + options.relativeTolerance) && ...
            outsideMaxRun(j, c) <= options.maxLagTime * (1 + options.relativeTolerance);
    end
end
fitA4 = fitMatrix(:, 1);
fitA2 = fitMatrix(:, 2);

fig = figure('Visible', 'off', 'Position', [60 60 1180 900]);
tiledlayout(4, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
legColors = lines(4);
legendHandles = gobjects(4, 1);
legendSet = false(4, 1);
for j = 1:4
    xMax = max(options.speedLimit, 1.05 * peakSpeed(j));
    omegaGrid = linspace(0, xMax, 500);
    for c = 1:numel(candidates)
        ax = nexttile((j - 1) * 2 + c);
        hold(ax, 'on');
        envCurve = envelopeVector(candidates(c), omegaGrid);
        plot(ax, omegaGrid, envCurve, 'k-', 'LineWidth', 1.4);
        xline(ax, candidates(c).noLoadSpeed, 'k:', 'LineWidth', 0.8);
        entries = channelData{j};
        for k = 1:numel(entries)
            leg = mod(k - 1, 4) + 1;
            sp = abs(entries(k).speed);
            tq = abs(entries(k).motorTorque);
            sel = isfinite(sp) & isfinite(tq) & tq >= 0.05 * options.torqueFloor;
            if nnz(sel) > 2000
                idx = find(sel);
                idx = idx(round(linspace(1, numel(idx), 2000)));
                sel = false(size(sp));
                sel(idx) = true;
            end
            hScatter = scatter(ax, sp(sel), tq(sel), 2, legColors(leg, :), 'filled', ...
                'MarkerFaceAlpha', 0.20);
            if ~legendSet(leg)
                legendHandles(leg) = hScatter;
                legendSet(leg) = true;
            end
        end
        xlim(ax, [0, xMax]);
        ylim(ax, [0, 1.05 * max(candidates(c).peakTorque, peakTorque(j) + 1)]);
        grid(ax, 'on');
        if fitMatrix(j, c)
            fitText = "fit";
        else
            fitText = "no fit";
        end
        title(ax, sprintf('%s on %s: %s, max run %.1f ms', jointNames(j), ...
            candidateIds(c), fitText, 1e3 * outsideMaxRun(j, c)), 'Interpreter', 'none');
        xlabel(ax, '|speed| [rad/s]');
        ylabel(ax, '|motor torque| [N m]');
    end
end
legEntries = arrayfun(@(l) sprintf('leg %d %s', l, legNames(l)), 1:4, 'UniformOutput', false);
lg = legend(legendHandles, legEntries, 'Orientation', 'horizontal');
lg.Layout.Tile = 'south';

if strlength(outputFile) > 0
    outDir = fileparts(outputFile);
    if strlength(outDir) > 0 && ~isfolder(outDir)
        mkdir(outDir);
    end
    exportgraphics(fig, outputFile, 'Resolution', 150);
end
close(fig);

fitTable = table(jointNames.', fitA4, fitA2, ...
    peakMotorTorque, rmsMotorTorque, loadedSpeedP95, ...
    marginRatio(:, 1), marginRatio(:, 2), ...
    coverageRatio(:, 1), coverageRatio(:, 2), ...
    1e3 * outsideTotalTime(:, 1), 1e3 * outsideTotalTime(:, 2), ...
    1e3 * outsideMaxRun(:, 1), 1e3 * outsideMaxRun(:, 2), ...
    demandMarginRatio(:, 1), demandMarginRatio(:, 2), ...
    peakTorque, peakSpeed, peakPower, peakMotorPower, peakCommandTorque, ...
    'VariableNames', {'joint', 'fitA4', 'fitA2', ...
    'peakMotorTorqueNm', 'rmsMotorTorqueNm', 'loadedSpeedP95RadPs', ...
    'marginA4', 'marginA2', 'coverageA4', 'coverageA2', ...
    'outsideTotalMsA4', 'outsideTotalMsA2', 'outsideMaxRunMsA4', 'outsideMaxRunMsA2', ...
    'commandMarginA4', 'commandMarginA2', 'peakTorqueNm', 'peakSpeedRadPs', ...
    'peakPowerW', 'peakMotorPowerW', 'peakCommandTorqueNm'});

analysis = struct();
analysis.jointNames = jointNames;
analysis.candidateIds = candidateIds;
analysis.marginRatio = marginRatio;
analysis.demandMarginRatio = demandMarginRatio;
analysis.coverageRatio = coverageRatio;
analysis.outsideTotalTime = outsideTotalTime;
analysis.outsideMaxRun = outsideMaxRun;
analysis.outsidePeakTorque = outsidePeakTorque;
analysis.outsidePeakSpeed = outsidePeakSpeed;
analysis.peakTorque = peakTorque;
analysis.peakSpeed = peakSpeed;
analysis.peakPower = peakPower;
analysis.peakMotorPower = peakMotorPower;
analysis.peakMotorMotoringPower = peakMotorMotoringPower;
analysis.peakMotorBrakingPower = peakMotorBrakingPower;
analysis.peakMotoringPower = peakMotoringPower;
analysis.peakBrakingPower = peakBrakingPower;
analysis.peakCommandTorque = peakCommandTorque;
analysis.peakMotorTorque = peakMotorTorque;
analysis.rmsMotorTorque = rmsMotorTorque;
analysis.loadedSpeedP95 = loadedSpeedP95;
analysis.sampleCount = sampleCount;
analysis.fitA4 = fitA4;
analysis.fitA2 = fitA2;
analysis.fitTable = fitTable;
analysis.criterion = struct('torqueFloor', options.torqueFloor, ...
    'maxLagTime', options.maxLagTime, 'relativeTolerance', options.relativeTolerance, ...
    'speedTorqueFloor', options.speedTorqueFloor);

fprintf(['Envelope excursion reporting: significant |tau| >= %.2f N m; fit uses peak/RMS torque ', ...
    'and loaded-speed p95 (torque floor %.2f N m); max continuous excursion %.1f ms\n'], ...
    options.torqueFloor, options.speedTorqueFloor, 1e3 * options.maxLagTime);
disp(fitTable);
end

function tauMax = envelopeVector(p, omega)
%ENVELOPEVECTOR Vectorized form of qddTorqueEnvelope.
w = abs(omega);
tauIdeal = zeros(size(w));
flat = w <= p.cornerSpeed;
tauIdeal(flat) = p.peakTorque;
falling = w > p.cornerSpeed & w < p.noLoadSpeed;
tauIdeal(falling) = p.peakTorque * (p.noLoadSpeed - w(falling)) / ...
    (p.noLoadSpeed - p.cornerSpeed);
tauPower = p.powerLimit ./ max(w, 1e-9);
tauMax = p.voltageDerating .* min(tauIdeal, tauPower);
end

function ratio = torqueEnvelopeRatio(torque, envelope, torqueFloor)
%TORQUEENVELOPERATIO Envelope ratio with a clean Inf at zero envelope.
ratio = zeros(size(torque));
significant = abs(torque) >= torqueFloor;
positiveEnv = envelope > 1e-12;
sel = significant & positiveEnv;
ratio(sel) = abs(torque(sel)) ./ envelope(sel);
ratio(significant & ~positiveEnv) = Inf;
end

function [totalTime, maxRun] = outsideDuration(time, outside)
%OUTSIDEDURATION Integrate and measure continuous outside-envelope segments.
time = time(:).';
outside = logical(outside(:).');
if numel(time) < 2 || ~any(outside)
    totalTime = 0.0;
    maxRun = 0.0;
    return;
end
dt = [diff(time), 0.0];
totalTime = sum(dt(outside));
edges = diff([false, outside, false]);
starts = find(edges == 1);
stops = find(edges == -1) - 1;
maxRun = 0.0;
for k = 1:numel(starts)
    maxRun = max(maxRun, sum(dt(starts(k):stops(k))));
end
end
