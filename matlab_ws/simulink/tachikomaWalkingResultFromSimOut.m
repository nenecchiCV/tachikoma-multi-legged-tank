function result = tachikomaWalkingResultFromSimOut(simOut, seed, scenario)
%TACHIKOMAWALKINGRESULTFROMSIMOUT Convert walking harness output to result form.
%   The z bus remains evaluation-only truth. The controller log channels are
%   unpacked by name using the slWalkingControllerVector layout. Truth
%   attitude is converted with the same simToRobot/euler convention as the
%   measurement path so estimator comparisons are apples-to-apples.

if nargin < 2 || isempty(seed), seed = 1; end
if nargin < 3 || isempty(scenario), scenario = struct(); end

result = struct();
result.seed = seed;
result.scenario = scenario;

measurement = simOut.yout.get(1).Values;
sens = simOut.yout.get(2).Values;
z = simOut.yout.get(3).Values;
estState = simOut.yout.get(4).Values;
ctrlOut = simOut.yout.get(5).Values;

result.time = sens.Time(:).';
Nt = numel(result.time);
raw = squeeze(sens.Data);
if size(raw, 1) ~= 181
    raw = raw.';
end
result.sensRaw = raw;
result.measurement = measurement;
result.truthBus = z;

% --- truth kinematics ---------------------------------------------------------
pos = reshape(z.bodyPosition.Data, 3, []);
if size(pos, 2) ~= Nt
    pos = reshape(z.bodyPosition.Data, 3, Nt);
end
result.truthPosition = pos; % robot frame x-forward/y-left/z-up
vel = reshape(z.bodyLinearVelocity.Data, 3, []);
result.truthVelocity = vel;
normalF = reshape(z.contactNormalForce.Data, 4, []);
result.truthNormalForce = normalF;
footPos = reshape(z.footPosition.Data, 4, 3, []);
result.truthFootPosition = footPos;
actT = reshape(z.actuatorTorque.Data, 4, 4, []);
result.truthActuatorTorque = actT;
tangentF = reshape(z.contactTangentForce.Data, 4, 3, []);
result.truthTangentForce = tangentF;

roll = zeros(1, Nt);
pitch = zeros(1, Nt);
yawv = zeros(1, Nt);
for k = 1:Nt
    Rsim = reshape(raw(1:9, k), 3, 3);
    e = rotationMatrixToEuler3D(simToRobotRotation3D(Rsim));
    roll(k) = e(1);
    pitch(k) = e(2);
    yawv(k) = e(3);
end
result.truthRoll = roll;
result.truthPitch = pitch;
result.truthYaw = yawv;
result.truthHeight = pos(3, :);

% --- estimator log ------------------------------------------------------------
estD = estState.Data;
result.estTime = estState.Time(:).';
result.estPosition = estD(:, 1:3).';
result.estVelocity = estD(:, 4:6).';
result.estEuler = estD(:, 7:9).';
fw = reshape(estD(:, 16:27).', 4, 3, []);
result.estFootWorld = fw;
result.estContactBinary = logical(estD(:, 482:485).');
result.estContactProbability = estD(:, 478:481).';

% --- controller log (slWalkingControllerVector layout, log at 265:312) -----------
ctrlD = ctrlOut.Data;
result.ctrlTime = ctrlOut.Time(:).';
log = struct();
log.mode = ctrlD(:, 265).';
log.estopActive = logical(ctrlD(:, 266).');
log.supportMargin = ctrlD(:, 267).';
log.poseReference = ctrlD(:, 268:270).';
log.bodyVelocityCommand = ctrlD(:, 271:273).';
log.walkingActive = logical(ctrlD(:, 274).');
log.wheelLockEngaged = logical(ctrlD(:, 275).');
log.qpExitflag = ctrlD(:, 276).';
log.wrenchErrorNorm = ctrlD(:, 277).';
log.earlyContactCount = ctrlD(:, 278).';
log.lateContactCount = ctrlD(:, 279).';
log.swingStartEvents = logical(ctrlD(:, 280:283).');
log.swingEndEvents = logical(ctrlD(:, 284:287).');
log.forcesYaw = reshape(ctrlD(:, 288:299).', 4, 3, []);
log.plannerYaw = ctrlD(:, 300).';
log.bodyRefXY = ctrlD(:, 301:302).';
log.bodyRefZ = ctrlD(:, 303).';
log.swingActive = logical(ctrlD(:, 304:307).');
log.wheelTorque = ctrlD(:, 308:311).';
log.ctrlTimeLogged = ctrlD(:, 312).';
result.ctrlLog = log;

% torque feedback section of the controller output (230:245)
result.ctrlTorque = reshape(ctrlD(:, 233:248).', 4, 4, []);

% planned contact positions ride inside the packed feedback state (38:49 of
% the ctrl vector layout) — exposed for support-margin evaluation.
result.ctrlContactsWorld = reshape(ctrlD(:, 38:49).', 4, 3, []);
result.ctrlMarchXY = ctrlD(:, 79:80).';
end
