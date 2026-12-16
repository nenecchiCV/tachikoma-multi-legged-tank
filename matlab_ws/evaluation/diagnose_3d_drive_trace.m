function [diag, T] = diagnose_3d_drive_trace(result, sampleTime)
%DIAGNOSE_3D_DRIVE_TRACE Build the standard Stage-5 drive diagnostic table.

if nargin < 2 || isempty(sampleTime)
    sampleTime = [];
end

z = result.truthBus;
ttTruth = z.bodyLinearVelocity.Time(:);
N = numel(ttTruth);
pos = reshapeSignal(z.bodyPosition.Data, 3, N);
vel = reshapeSignal(z.bodyLinearVelocity.Data, 3, N);
quat = reshapeSignal(z.bodyOrientationQuat.Data, 4, N);
footPos = reshape(z.footPosition.Data, 4, 3, N);
normalF = reshape(z.contactNormalForce.Data, 4, N);
tangF = reshape(z.contactTangentForce.Data, 4, 3, N);

ctrlTime = result.ctrlOut.Time(:);
ctrlData = result.ctrlOut.Data;
estData = result.estState.Data;
if isempty(sampleTime)
    tDiag = ctrlTime;
else
    tDiag = sampleTime(:);
end

n = numel(tDiag);
truthVx = interp1(ttTruth, vel(1, :), tDiag, 'linear', 'extrap');
truthX = interp1(ttTruth, pos(1, :), tDiag, 'linear', 'extrap');
truthZ = interp1(ttTruth, pos(3, :), tDiag, 'linear', 'extrap');
estVx = sampleFixed(estData(:, 4), result.estState.Time(:), tDiag);
estPitch = sampleFixed(estData(:, 8), result.estState.Time(:), tDiag);
vDes = sampleFixed(ctrlData(:, 52), ctrlTime, tDiag);
mode = sampleFixed(ctrlData(:, 50), ctrlTime, tDiag);
wheelTorque = sampleFixed(ctrlData(:, 24:27), ctrlTime, tDiag);
tractionCmd = sum(wheelTorque, 2) / 0.03;

truthPitch = zeros(n, 1);
verticalMoment = zeros(n, 1);
tractionMoment = zeros(n, 1);
tractionActual = zeros(n, 1);
frontArm = zeros(n, 1);
rearArm = zeros(n, 1);
bodyX = zeros(n, 1);
bodyZ = zeros(n, 1);
truthIndex = round(interp1(ttTruth, (1:N)', tDiag, 'linear', 'extrap'));
truthIndex = min(max(truthIndex, 1), N);
for k = 1:n
    it = truthIndex(k);
    R = quatToRotationLocal(quat(:, it));
    euler = rotationMatrixToEuler3D(R);
    truthPitch(k) = euler(2);
    feet = footPos(:, :, it);
    fz = normalF(:, it);
    fx = tangF(:, 1, it);
    dx = feet(:, 1) - pos(1, it);
    dz = feet(:, 3) - pos(3, it);
    verticalMoment(k) = sum(dx .* fz);
    tractionMoment(k) = -sum(dz .* fx);
    tractionActual(k) = sum(fx);
    frontArm(k) = mean(dx(1:2));
    rearArm(k) = mean(dx(3:4));
    bodyX(k) = pos(1, it);
    bodyZ(k) = pos(3, it);
end
legLen = sampleFixed(estData(:, 76:79), result.estState.Time(:), tDiag);
frontLen = mean(legLen(:, 1:2), 2);
rearLen = mean(legLen(:, 3:4), 2);
netMoment = verticalMoment + tractionMoment;
estVxError = estVx - truthVx;

startup = tDiag >= 0.24 & tDiag <= min(1.5, tDiag(end));
steady = tDiag >= max(0.0, tDiag(end) - 0.5);

diag = struct();
diag.time = tDiag;
diag.mode = mode;
diag.truthX = truthX;
diag.truthZ = truthZ;
diag.bodyX = bodyX;
diag.bodyZ = bodyZ;
diag.truthVx = truthVx;
diag.estVx = estVx;
diag.estVxError = estVxError;
diag.vDes = vDes;
diag.truthPitch = truthPitch;
diag.estPitch = estPitch;
diag.tractionCmd = tractionCmd;
diag.tractionActual = tractionActual;
diag.verticalMoment = verticalMoment;
diag.tractionMoment = tractionMoment;
diag.netMoment = netMoment;
diag.frontArm = frontArm;
diag.rearArm = rearArm;
diag.frontLen = frontLen;
diag.rearLen = rearLen;
diag.metrics = struct( ...
    'startupNetMomentPeak', max(abs(netMoment(startup))), ...
    'startupPitchPeakDeg', rad2deg(max(abs(truthPitch(startup)))), ...
    'startupEstVxErrorPeak', max(abs(estVxError(startup))), ...
    'steadyVxTruthMean', mean(truthVx(steady)), ...
    'steadyEstVxErrorMax', max(abs(estVxError(steady))), ...
    'steadyPitchMeanDeg', rad2deg(mean(truthPitch(steady))), ...
    'steadyPitchAbsMaxDeg', rad2deg(max(abs(truthPitch(steady)))));

tableTime = (0.24:0.02:min(2.0, tDiag(end))).';
if isempty(sampleTime)
    rowIndex = round(tableTime / 0.0005) + 1;
    rows = rowIndex(rowIndex >= 1 & rowIndex <= n);
else
    [~, rows] = min(abs(tDiag - tableTime.'), [], 1);
    rows = rows(:);
end
T = table(diag.time(rows), truthVx(rows), estVx(rows), rad2deg(estPitch(rows)), ...
    tractionCmd(rows), tractionActual(rows), verticalMoment(rows), ...
    tractionMoment(rows), netMoment(rows), frontArm(rows), rearArm(rows), ...
    frontLen(rows), rearLen(rows), 'VariableNames', {'time','truthVx','estVx', ...
    'estPitchDeg','tractionCmd','tractionActual','verticalMoment','tractionMoment', ...
    'netMoment','frontArm','rearArm','frontLen','rearLen'});
end

function x = reshapeSignal(data, width, N)
x = squeeze(data);
if isvector(x)
    x = reshape(x, width, []);
end
if size(x, 1) ~= width
    x = reshape(x, width, []);
end
if size(x, 2) ~= N
    x = reshape(x, width, N);
end
end

function y = sampleFixed(data, tData, tOut)
y = zeros(numel(tOut), size(data, 2));
for c = 1:size(data, 2)
    y(:, c) = interp1(tData, data(:, c), tOut, 'previous', 'extrap');
end
end

function R = quatToRotationLocal(q)
w = q(1); x = q(2); y = q(3); zv = q(4);
R = [1 - 2*(y*y + zv*zv), 2*(x*y - zv*w), 2*(x*zv + y*w); ...
     2*(x*y + zv*w), 1 - 2*(x*x + zv*zv), 2*(y*zv - x*w); ...
     2*(x*zv - y*w), 2*(y*zv + x*w), 1 - 2*(x*x + y*y)];
end
