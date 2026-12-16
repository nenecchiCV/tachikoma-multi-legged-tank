function metrics = evaluate_3d_drive_bench(result)
%EVALUATE_3D_DRIVE_BENCH Score flat-ground drive behavior for Stage 5.

cp = tachikomaController4LegParams('multibody');
[diag, ~] = diagnose_3d_drive_trace(result);

time = diag.time(:);
vx = diag.truthVx(:);
pitch = diag.truthPitch(:);
estErr = diag.estVxError(:);
tEnd = time(end);
startup = time >= 0.24 & time <= min(1.5, tEnd);
steady = time >= max(0.0, tEnd - 0.5);

if isfield(result, 'phaseMetrics') && ~isempty(result.phaseMetrics)
    roll = result.phaseMetrics.rollTrace(:);
    yaw = result.phaseMetrics.yawTrace(:);
    phaseTime = result.phaseMetrics.channels.time(:);
    roll = interp1(phaseTime, roll, time, 'linear', 'extrap');
    yaw = interp1(phaseTime, yaw, time, 'linear', 'extrap');
else
    roll = zeros(size(time));
    yaw = zeros(size(time));
end
modeEnd = diag.mode(end);
if isfield(result, 'phaseMetrics') && ~isempty(result.phaseMetrics)
    modeEnd = result.phaseMetrics.modeEnd;
end
xEnd = diag.truthX(end);
if isfield(result, 'summary') && isfield(result.summary, 'bodyXEnd')
    xEnd = result.summary.bodyXEnd;
end

metrics = struct();
metrics.seed = result.seed;
metrics.tEnd = tEnd;
metrics.modeEnd = modeEnd;
metrics.xEnd = xEnd;
metrics.vxEnd = vx(end);
metrics.vxSteadyMean = mean(vx(steady));
metrics.vxSteadyError = metrics.vxSteadyMean - cp.vDrive;
metrics.vxStartupPeakError = max(abs(cp.vDrive - vx(startup)));
metrics.estVxStartupErrorPeak = max(abs(estErr(startup)));
metrics.estVxSteadyErrorMax = max(abs(estErr(steady)));
metrics.pitchStartupPeakDeg = rad2deg(max(abs(pitch(startup))));
metrics.pitchSteadyMeanDeg = rad2deg(mean(pitch(steady)));
metrics.pitchSteadyAbsMaxDeg = rad2deg(max(abs(pitch(steady))));
metrics.rollAbsMaxDeg = rad2deg(max(abs(roll)));
metrics.yawAbsMaxDeg = rad2deg(max(abs(yaw)));
metrics.netPitchMomentStartupPeak = max(abs(diag.netMoment(startup)));
metrics.tractionActualSteadyMean = mean(diag.tractionActual(steady));
metrics.tractionCmdSteadyMean = mean(diag.tractionCmd(steady));

metrics.vxPass = metrics.vxSteadyMean >= 0.9 * cp.vDrive && ...
    abs(metrics.vxSteadyError) <= 0.05;
metrics.estimatorVxPass = metrics.estVxSteadyErrorMax <= 0.05;
metrics.pitchPass = metrics.pitchSteadyAbsMaxDeg <= 2.0 && ...
    metrics.pitchStartupPeakDeg <= 5.0;
metrics.modePass = modeEnd == 1;
metrics.pass = metrics.vxPass && metrics.estimatorVxPass && ...
    metrics.pitchPass && metrics.modePass;
end
