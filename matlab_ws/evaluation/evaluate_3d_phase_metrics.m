function phase = evaluate_3d_phase_metrics(result)
%EVALUATE_3D_PHASE_METRICS Extract phase-wise 4-leg 3-D multibody jump metrics.
%   The function uses evaluation-only truth logs. It aligns the fixed-rate
%   controller/estimator outputs to the variable-rate Simscape sensor log and
%   records takeoff state, per-leg liftoff timing, edge clearance, wall
%   contact, landing state, attitude excursions, and joint torque/power peaks
%   for the Stage-5 gate evaluation.

p = tachikoma3DParams();
cpEval = tachikomaControllerParams('multibody_baseline');
g = p.skeleton.geometry;
t = result.time(:).';
N = numel(t);

modeFixed = squeeze(result.mode.Data).';
mode = interp1(result.mode.Time(:).', modeFixed, t, 'previous', 'extrap');

z = result.truthBus;
pos = reshape3(z.bodyPosition.Data, 3, N);
quat = reshape3(z.bodyOrientationQuat.Data, 4, N);
vel = reshape3(z.bodyLinearVelocity.Data, 3, N);
omegaBody = reshape3(z.bodyAngularVelocity.Data, 3, N);
footPos = reshape(z.footPosition.Data, 4, 3, N);
normalF = reshape(z.contactNormalForce.Data, 4, []);
if size(normalF, 2) ~= N
    normalF = reshape(normalF, 4, N);
end
wallF = reshape(z.wallContactForce.Data, 4, 3, N);
actT = reshape(z.actuatorTorque.Data, 4, 4, N);
actP = reshape(z.actuatorPower.Data, 4, 4, N);

% Attitude traces from the truth quaternion.
roll = zeros(1, N);
pitch = zeros(1, N);
yaw = zeros(1, N);
for k = 1:N
    R = quatToRotationMatrix(quat(:, k));
    e = rotationMatrixToEuler3D(R);
    roll(k) = e(1);
    pitch(k) = e(2);
    yaw(k) = e(3);
end

idxCrouch = find(mode == cpEval.modeCrouch, 1, 'first');
idxBoost = find(mode == cpEval.modeBoost, 1, 'first');
idxFlight = find(mode == cpEval.modeFlight, 1, 'first');
idxLand = find(mode == cpEval.modeLand, 1, 'first');
idxFinish = find(mode == cpEval.modeFinish, 1, 'first');

phase = struct();
phase.seed = result.seed;
phase.modeEnd = round(mode(end));
phase.drive = phaseSegment(t, idxCrouch);
phase.crouch = phaseSegment(t, idxBoost);
phase.boostExit = phaseSample3D(t, pos, vel, roll, pitch, yaw, omegaBody, idxFlight);
phase.landing = phaseSample3D(t, pos, vel, roll, pitch, yaw, omegaBody, idxLand);
phase.finish = phaseSample3D(t, pos, vel, roll, pitch, yaw, omegaBody, idxFinish);

% Per-leg liftoff timing using vertical contact force.
contact = normalF > p.contactThreshold;
if ~isempty(idxBoost)
    tBoost = t(idxBoost);
    holdOff = 0.018;
    phase.legLiftoffTime = nan(4, 1);
    for leg = 1:4
        iLift = firstSustainedOff(contact(leg, :), t, tBoost, holdOff);
        if ~isempty(iLift)
            phase.legLiftoffTime(leg) = t(iLift);
        end
    end
    iAir = firstSustainedOn(~any(contact, 1), t, tBoost, 0.012);
    if isempty(iAir) && all(isfinite(phase.legLiftoffTime))
        [~, iAir] = max(phase.legLiftoffTime);
        iAir = find(t >= phase.legLiftoffTime(iAir), 1, 'first');
    end
    phase.liftoff = phaseSample3D(t, pos, vel, roll, pitch, yaw, omegaBody, iAir);
else
    phase.legLiftoffTime = nan(4, 1);
    phase.liftoff = emptyPhaseSample3D();
end

% Edge clearance per leg: wheel-contact-point height above the step surface
% at the first center-x crossing of the riser line.
stepX = p.stepX;
stepH = p.stepHeight;
phase.crossing.clearance = nan(4, 1);
phase.crossing.time = nan(4, 1);
footBottom = squeeze(footPos(:, 3, :)) - g.wheelRadius;
for leg = 1:4
    footX = squeeze(footPos(leg, 1, :)).';
    idxCross = find(footX >= stepX, 1, 'first');
    if ~isempty(idxCross)
        phase.crossing.clearance(leg) = footBottom(leg, idxCross) - stepH;
        phase.crossing.time(leg) = t(idxCross);
    end
end
phase.minClearance = min(phase.crossing.clearance);
phase.minClearanceFront = min(phase.crossing.clearance(1:2));
phase.minClearanceRear = min(phase.crossing.clearance(3:4));

% Windowed minimum clearance near the edge, as in the planar evaluation.
windowValues = [];
for leg = 1:4
    footX = squeeze(footPos(leg, 1, :)).';
    inWindow = footX >= stepX - 0.02 & footX <= stepX + 0.45;
    if any(inWindow)
        windowValues = [windowValues, footBottom(leg, inWindow) - stepH]; %#ok<AGROW>
    end
end
if isempty(windowValues)
    phase.minClearanceWindow = NaN;
else
    phase.minClearanceWindow = min(windowValues);
end

% Side-wall (riser) contact: the x-forward component of the step-contact
% normal force. The z-up component is the normal load on the step top.
wallX = squeeze(wallF(:, 1, :));
if size(wallX, 1) ~= 4
    wallX = reshape(wallX, 4, N);
end
wallZ = squeeze(wallF(:, 3, :));
if size(wallZ, 1) ~= 4
    wallZ = reshape(wallZ, 4, N);
end
phase.wallPeakX = max(abs(wallX), [], 'all');
phase.wallPeakZ = max(abs(wallZ), [], 'all');
flightEnd = N;
if ~isempty(idxLand)
    flightEnd = idxLand;
end
if ~isempty(idxFlight)
    flightIdx = idxFlight:flightEnd;
else
    flightIdx = 1:N;
end
phase.wallPeakFlightX = max(abs(wallX(:, flightIdx)), [], 'all');
phase.wallPeakFlightZ = max(abs(wallZ(:, flightIdx)), [], 'all');

% Attitude excursions. Post-landing values use the LAND mode entry onward so
% transient flight attitude does not count against the landing-quality gate.
phase.maxAbsRoll = max(abs(roll));
phase.maxAbsPitch = max(abs(pitch));
phase.maxAbsYaw = max(abs(yaw));
if ~isempty(idxLand)
    postIdx = idxLand:N;
else
    postIdx = N;
end
phase.maxAbsRollPostLanding = max(abs(roll(postIdx)));
phase.maxAbsYawPostLanding = max(abs(yaw(postIdx)));
phase.rollEnd = roll(end);
phase.pitchEnd = pitch(end);
phase.yawEnd = yaw(end);
phase.rollTrace = roll;
phase.pitchTrace = pitch;
phase.yawTrace = yaw;

% Joint torque/power peaks. Columns are hipRoll/hipPitch/knee/wheel.
phase.peakJointTorque = max(abs(actT), [], 3);
phase.peakJointPower = max(abs(actP), [], 3);
phase.peakPowerTotal = max(sum(sum(abs(actP), 2), 1), [], 3);
phase.actuatorTorque = actT;
phase.actuatorPower = actP;
phase.jointSpeed = actuatorSpeedFromRaw3D(result, N);
phase.actuatorTorqueLimit = actuatorTorqueLimitFromRaw3D(result, N);
phase.actuatorMotorTorque = actuatorMotorTorqueFromOutput3D(actT, phase.jointSpeed, result);
phase.actuatorTorqueCmd = actuatorTorqueCommandAtTimes3D(result, t);

phase.finishReached = ~isempty(idxFinish);
phase.finishTime = phase.finish.time;
phase.landingTime = phase.landing.time;
phase.liftoffTime = phase.liftoff.time;
phase.signalCount = N;
phase.channels = struct( ...
    'time', t, ...
    'mode', mode, ...
    'position', pos, ...
    'velocity', vel, ...
    'normalForce', normalF, ...
    'contact', contact, ...
    'footBottomZ', footBottom, ...
    'wallX', wallX, ...
    'wallZ', wallZ);
end

function speed = actuatorSpeedFromRaw3D(result, N)
%ACTUATORSPEEDFROMRAW3D Direct actuator-coordinate speed traces.
%   Hip roll/pitch use their encoder rates directly. The ideal parallel knee
%   actuator drives absolute knee angle, so its speed is hipPitch + kneeRel.
%   The wheel actuator input is sign-inverted relative to the wheel joint
%   encoder in the leg model. Columns are hipRoll/hipPitch/knee/wheel.
speed = nan(4, 4, N);
if isfield(result, 'sensRaw') && size(result.sensRaw, 2) >= N
    raw = result.sensRaw;
    for leg = 1:4
        base = 22 + (leg - 1) * 40;
        speed(leg, 1, :) = raw(base + 3, 1:N);
        speed(leg, 2, :) = raw(base + 4, 1:N);
        speed(leg, 3, :) = raw(base + 4, 1:N) + raw(base + 5, 1:N);
        speed(leg, 4, :) = -raw(base + 6, 1:N);
    end
    return;
end

% Fallback for older reduced logs that do not carry sensRaw. This ratio is
% ill-conditioned near zero torque and is retained only for compatibility.
if isfield(result, 'truthBus')
    actT = reshape(result.truthBus.actuatorTorque.Data, 4, 4, N);
    actP = reshape(result.truthBus.actuatorPower.Data, 4, 4, N);
    mask = abs(actT) > 1e-6;
    speed(mask) = actP(mask) ./ actT(mask);
end
end

function limit = actuatorTorqueLimitFromRaw3D(result, N)
%ACTUATORTORQUELIMITFROMRAW3D Direct actuator torque-limit traces.
%   Columns are hipRoll/hipPitch/knee/wheel. The leg raw layout stores four
%   output-torque scalars, then four torque-limit scalars, then four powers.
limit = nan(4, 4, N);
if isfield(result, 'sensRaw') && size(result.sensRaw, 2) >= N
    raw = result.sensRaw;
    for leg = 1:4
        base = 22 + (leg - 1) * 40;
        for joint = 1:4
            limit(leg, joint, :) = raw(base + 31 + joint, 1:N);
        end
    end
end
end

function motorTorque = actuatorMotorTorqueFromOutput3D(outputTorque, jointSpeed, result)
%ACTUATORMOTORTORQUEFROMOUTPUT3D Reconstruct pre-friction actuator torque.
%   qddActuatorStep forms output torque as state torque minus scaled Coulomb
%   and viscous loss. The envelope limits the pre-friction state torque, so
%   add the scenario-scaled loss back for envelope assessment.
[channelParams, frictionScales] = actuatorChannelSpec3D(result);
motorTorque = nan(size(outputTorque));
for joint = 1:4
    ap = channelParams(joint);
    speed = squeeze(jointSpeed(:, joint, :));
    loss = frictionScales(joint) * (ap.coulombFriction * tanh(speed / 0.02) + ap.viscousFriction * speed);
    motorTorque(:, joint, :) = squeeze(outputTorque(:, joint, :)) + loss;
end
end

function [channelParams, frictionScales] = actuatorChannelSpec3D(result)
%ACTUATORCHANNELSPEC3D Resolve scenario actuator variants and loss scaling.
legVariant = 1.0;
wheelVariant = 4.0;
frictionScale = 1.0;
wheelFrictionScale = 1.0;
if isfield(result, 'scenarioVariables') && isstruct(result.scenarioVariables)
    sv = result.scenarioVariables;
    if isfield(sv, 'tachikomaLegActuatorVariant'), legVariant = sv.tachikomaLegActuatorVariant; end
    if isfield(sv, 'tachikomaWheelActuatorVariant'), wheelVariant = sv.tachikomaWheelActuatorVariant; end
    if isfield(sv, 'tachikomaActuatorFrictionScale'), frictionScale = sv.tachikomaActuatorFrictionScale; end
    if isfield(sv, 'tachikomaWheelActuatorFrictionScale'), wheelFrictionScale = sv.tachikomaWheelActuatorFrictionScale; end
end
if legVariant == 2
    pLeg = qddActuatorParams('GIM6010-8');
else
    pLeg = qddActuatorParams('GIM8108-8');
end
if wheelVariant == 3
    pWheel = qddActuatorParams('GM3506-2Hub');
elseif wheelVariant == 2
    pWheel = qddActuatorParams('GIM6010-8');
elseif wheelVariant == 1
    pWheel = qddActuatorParams('GIM8108-8');
else
    pWheel = qddActuatorParams('RepeatMax24-27Hub');
end
channelParams = [pLeg, pLeg, pLeg, pWheel];
frictionScales = [frictionScale, frictionScale, frictionScale, frictionScale * wheelFrictionScale];
end

function cmd = actuatorTorqueCommandAtTimes3D(result, t)
%ACTUATORTORQUECOMMANDATTIMES3D Sample-held controller torque commands.
%   Columns are hipRoll/hipPitch/knee/wheel, aligned by zero-order hold to
%   the variable-rate truth timestamps used by the phase metrics.
N = numel(t);
cmd = nan(4, 4, N);
if ~isfield(result, 'ctrlOut') || ~isprop(result.ctrlOut, 'Data') || isempty(result.ctrlOut.Data)
    return;
end
tc = result.ctrlOut.Time(:);
data = result.ctrlOut.Data;
if ~ismatrix(data)
    data = squeeze(data);
end
if size(data, 1) ~= numel(tc) || size(data, 2) < 27 || numel(tc) < 2
    return;
end
for joint = 1:4
    for leg = 1:4
        col = 12 + (joint - 1) * 4 + (leg - 1);
        cmd(leg, joint, :) = interp1(tc, data(:, col), t, 'previous', 'extrap');
    end
end
end

function x = reshape3(data, width, N)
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

function R = quatToRotationMatrix(q)
%QUATTOROTATIONMATRIX Body-to-world rotation from scalar-first quaternion.
w = q(1); x = q(2); y = q(3); zv = q(4);
R = [1 - 2*(y*y + zv*zv), 2*(x*y - zv*w), 2*(x*zv + y*w); ...
     2*(x*y + zv*w), 1 - 2*(x*x + zv*zv), 2*(y*zv - x*w); ...
     2*(x*zv - y*w), 2*(y*zv + x*w), 1 - 2*(x*x + y*y)];
end

function seg = phaseSegment(t, idx)
seg = struct('reached', ~isempty(idx), 'time', NaN, 'x', NaN);
if ~isempty(idx)
    seg.time = t(idx);
end
end

function s = phaseSample3D(t, pos, vel, roll, pitch, yaw, omegaBody, idx)
s = emptyPhaseSample3D();
if isempty(idx)
    return;
end
s.reached = true;
s.time = t(idx);
s.x = pos(1, idx);
s.y = pos(2, idx);
s.z = pos(3, idx);
s.vx = vel(1, idx);
s.vy = vel(2, idx);
s.vz = vel(3, idx);
s.roll = roll(idx);
s.theta = pitch(idx);
s.yaw = yaw(idx);
s.omega = omegaBody(2, idx);
s.omegaBody = omegaBody(:, idx).';
end

function s = emptyPhaseSample3D()
s = struct('reached', false, 'time', NaN, 'x', NaN, 'y', NaN, 'z', NaN, ...
    'vx', NaN, 'vy', NaN, 'vz', NaN, 'roll', NaN, 'theta', NaN, 'yaw', NaN, ...
    'omega', NaN, 'omegaBody', [NaN, NaN, NaN]);
end

function idx = firstSustainedOff(contactFlag, t, tStart, holdTime)
idx = [];
n = numel(t);
for k = find(t >= tStart, 1, 'first'):n
    if ~contactFlag(k)
        kEnd = find(t >= t(k) + holdTime, 1, 'first');
        if isempty(kEnd)
            kEnd = n;
        end
        if ~any(contactFlag(k:kEnd))
            idx = k;
            return;
        end
    end
end
end

function idx = firstSustainedOn(flag, t, tStart, holdTime)
idx = [];
n = numel(t);
for k = find(t >= tStart, 1, 'first'):n
    if flag(k)
        kEnd = find(t >= t(k) + holdTime, 1, 'first');
        if isempty(kEnd)
            kEnd = n;
        end
        if all(flag(k:kEnd))
            idx = k;
            return;
        end
    end
end
end
