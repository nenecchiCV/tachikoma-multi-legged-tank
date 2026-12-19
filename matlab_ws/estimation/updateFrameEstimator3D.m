function est = updateFrameEstimator3D(est, meas, dt, p)
%UPDATEFRAMEESTIMATOR3D Sensor-only 3-D four-leg state estimator.
%   The estimator consumes IMU, encoder, wheel, contact-load, and step-sensor
%   measurements only. Plant truth is not an input. Orientation is x-forward,
%   y-left, z-up; pitch is positive nose-up.

if nargin < 4 || isempty(p)
    p = tachikoma3DParams();
end

% Initial bias calibration while the vehicle is intentionally stationary.
if ~est.calibrated
    expectedAccel = [0.0; 0.0; p.g];
    stationaryMeas = norm(meas.imuGyro) < 0.05 && ...
        abs(meas.imuAccel(3) - p.g) < 0.6 && ...
        abs(meas.imuAccel(1)) < 0.5 && abs(meas.imuAccel(2)) < 0.5;
    if stationaryMeas
        alphaCal = min(1, dt / 0.05);
        est.biasA = est.biasA + alphaCal * ((meas.imuAccel - expectedAccel) - est.biasA);
        est.biasG = est.biasG + alphaCal * (meas.imuGyro - est.biasG);
    end
    est.calibTime = est.calibTime + dt;
    if est.calibTime >= 0.25
        est.calibrated = true;
    end
end

fb = meas.imuAccel - est.biasA;
gyro = meas.imuGyro - est.biasG;

% Encoder filtering. Position and rate channels use separate time constants,
% mirroring the planar estimator while preserving the four-leg vectors.
tauPos = 0.006;
tauRate = 0.018;
est.jointPositionFiltered = est.jointPositionFiltered + ...
    (meas.jointPosition - est.jointPositionFiltered) * dt / (tauPos + dt);
est.jointVelocityFiltered = est.jointVelocityFiltered + ...
    (meas.jointVelocity - est.jointVelocityFiltered) * dt / (tauRate + dt);
est.jointPosition = est.jointPositionFiltered;
est.jointVelocity = meas.jointVelocity;

leg = jointToLeg3D(est.jointPositionFiltered, meas.jointVelocity, ...
    p.skeleton.geometry.thighLength);
hipPositions = p.skeleton.geometry.hipPositions;
est.legRel = leg.position + hipPositions;
est.legRelVel = leg.velocity;
est.legForward = leg.position(:, 1);
est.legForwardRate = leg.velocity(:, 1);
est.legLateral = leg.position(:, 2);
est.legLateralRate = leg.velocity(:, 2);
est.legLen = leg.length;
est.legLenRate = leg.lengthRate;
est.forwardAngle = leg.forwardAngle;
est.lateralAngle = leg.lateralAngle;
est.meanLen = mean(est.legLen);
est.meanLenRate = mean(est.legLenRate);

% IMU strapdown prediction.
R = eulerToRotationMatrix3D(est.euler);
accWorld = R * fb - [0.0; 0.0; p.g];
if any(meas.footNormalForce(:) > 1.5 * p.contactThreshold)
    accWorld = accWorld * p.contactAccelTrust;
end
est.velocity = est.velocity + accWorld * dt;
est.position = est.position + est.velocity * dt;
R = propagateRotationBodyRate(R, gyro, dt);
est.euler = rotationMatrixToEuler3D(R);
est.omega = est.omega + (gyro - est.omega) * dt / (0.010 + dt);

% Load-threshold contact determination with asymmetric debounce.
rawContact = meas.footNormalForce(:) > p.contactThreshold;
for i = 1:4
    if rawContact(i)
        est.contactOnTime(i) = est.contactOnTime(i) + dt;
        est.contactOffTime(i) = 0.0;
    else
        est.contactOnTime(i) = 0.0;
        est.contactOffTime(i) = est.contactOffTime(i) + dt;
    end
    if est.contact(i) && est.contactOffTime(i) > 0.012
        est.contact(i) = false;
    elseif ~est.contact(i) && est.contactOnTime(i) > 0.005
        est.contact(i) = true;
    end
end
est.anyContact = any(est.contact);
est.allContacts = all(est.contact);
if est.anyContact
    est.airTime = 0.0;
else
    est.airTime = est.airTime + dt;
end

alphaForce = dt / (0.025 + dt);
est.footNormalForceFiltered = est.footNormalForceFiltered + ...
    alphaForce * (meas.footNormalForce(:) - est.footNormalForceFiltered);
massScaleRaw = sum(max(est.footNormalForceFiltered, 0.0)) / ...
    max(p.skeleton.massFrame * p.g, 1e-9);
massScaleRaw = min(max(massScaleRaw, 0.80), 1.20);
steadySupport = est.allContacts && abs(est.velocity(3)) < 0.20 && ...
    abs(est.meanLenRate) < 0.12 && abs(accWorld(3)) < 1.0 && norm(gyro) < 0.5;
if ~est.calibrated
    massSampleValid = stationaryMeas && all(meas.footContact(:));
    massTimeConstant = 0.04;
else
    massSampleValid = steadySupport;
    massTimeConstant = 0.40;
end
if massSampleValid
    alphaMass = dt / (massTimeConstant + dt);
    est.massScaleEstimate = est.massScaleEstimate + ...
        alphaMass * (massScaleRaw - est.massScaleEstimate);
    est.massEstimateConfidence = min(1.0, est.massEstimateConfidence + dt / 0.25);
else
    est.massEstimateConfidence = max(0.0, est.massEstimateConfidence - dt / 1.0);
end
est.massScaleEstimate = min(max(est.massScaleEstimate, 0.80), 1.20);

% Sparse forward step measurement, propagated between valid samples using the
% current forward-position estimate.
if meas.stepValid
    if isfinite(est.stepDist)
        est.stepDist = est.stepDist + 0.35 * (meas.stepDistance - est.stepDist);
        est.stepHeight = est.stepHeight + 0.35 * (meas.stepHeight - est.stepHeight);
    else
        est.stepDist = meas.stepDistance;
        est.stepHeight = meas.stepHeight;
    end
    est.stepX = est.position(1) + p.stepSensorX + est.stepDist;
    est.stepConfidence = min(est.stepConfidence + 1, 20);
elseif est.stepConfidence > 0 && isfinite(est.stepX)
    est.stepDist = est.stepX - (est.position(1) + p.stepSensorX);
end
est.stepKnown = est.stepConfidence >= 3 && isfinite(est.stepDist);

% Contact-constrained foot positions in the world frame.
R = eulerToRotationMatrix3D(est.euler);
footRelWorld = zeros(4, 3);
groundHeight = zeros(4, 1);
footStepDistances = inf(4, 1);
for i = 1:4
    relW = (R * est.legRel(i, :).').';
    footRelWorld(i, :) = relW;
    footRelX = relW(1);
    footStepDist = inf;
    if est.stepKnown && isfinite(est.stepDist)
        footStepDist = est.stepDist + p.stepSensorX - footRelX;
    end
    footStepDistances(i) = footStepDist;
    if est.stepKnown && footStepDist < -0.015
        groundHeight(i) = est.stepHeight;
    end
end

% Vertical position correction from contacting feet.
zResSum = 0.0;
zCount = 0;
for i = 1:4
    strongContact = est.contact(i) && meas.footNormalForce(i) > 1.5 * p.contactThreshold;
    edgeAmbiguous = est.stepKnown && abs(footStepDistances(i)) < p.stepEdgeMargin;
    if strongContact && ~edgeAmbiguous
        zMeas = groundHeight(i) - footRelWorld(i, 3);
        zResSum = zResSum + (zMeas - est.position(3));
        zCount = zCount + 1;
    end
end
if zCount > 0
    zRes = zResSum / zCount;
    est.position(3) = est.position(3) + 30.0 * zRes * dt;
    est.velocity(3) = est.velocity(3) + p.contactHeightVelocityCorrectionGain * zRes * dt;
    est.heightResidual = zRes;
else
    est.heightResidual = 0.0;
end

% Contact velocity constraints. For a nonslipping foot,
% vBody + omega x (R*r) + R*drJoint = 0.
vResSum = zeros(3, 1);
vCount = 0;
omegaWorld = R * est.omega;
for i = 1:4
    strongContact = est.contact(i) && meas.footNormalForce(i) > 1.5 * p.contactThreshold;
    if strongContact
        relW = R * est.legRel(i, :).';
        jointVelW = R * est.legRelVel(i, :).';
        vMeas = -cross(omegaWorld, relW) - jointVelW;
        vResSum = vResSum + (vMeas - est.velocity);
        vCount = vCount + 1;
    end
end
if vCount > 0
    vRes = vResSum / vCount;
    % Rolling wheel centers are not anchored in the forward direction: they
    % advance at the rolling speed, which the wheel odometry correction
    % observes. Applying the foot-fixed constraint to the forward component
    % would drag the velocity estimate toward zero in proportion to the
    % drive speed, so only the lateral/vertical non-slip information is kept.
    vResBody = R.' * vRes;
    vResBody(1) = 0.0;
    vRes = R * vResBody;
    est.velocity = est.velocity + p.contactVelocityCorrectionGain * vRes * dt;
    est.velocityResidual = vRes;
else
    est.velocityResidual = zeros(3, 1);
end

% Roll/pitch measurement from leg-length differences on a common terrain
% level. At least three contacting feet are required; four are used when
% available. The small-angle measurement is blended as a bounded correction.
[rollMeasLeg, pitchMeasLeg, attitudeCount] = legAttitudeMeasurement(est, groundHeight);
if attitudeCount >= 3
    rollRes = wrapPiLocal(rollMeasLeg - est.euler(1));
    pitchRes = wrapPiLocal(pitchMeasLeg - est.euler(2));
    est.euler(1) = est.euler(1) + 6.0 * rollRes * dt;
    est.euler(2) = est.euler(2) + 6.0 * pitchRes * dt;
    est.rollResidual = rollRes;
    est.pitchResidual = pitchRes;
else
    est.rollResidual = 0.0;
    est.pitchResidual = 0.0;
end

% Low-dynamic accelerometer tilt is a secondary roll/pitch correction.
if est.anyContact
    fbNorm = norm(fb);
    if abs(fbNorm - p.g) < 1.5
        pitchMeasAccel = asin(min(max(fb(1) / max(fbNorm, 1e-6), -1), 1));
        rollMeasAccel = asin(min(max(fb(2) / max(fbNorm, 1e-6), -1), 1));
        est.euler(1) = est.euler(1) + 1.5 * wrapPiLocal(rollMeasAccel - est.euler(1)) * dt;
        est.euler(2) = est.euler(2) + 1.5 * wrapPiLocal(pitchMeasAccel - est.euler(2)) * dt;
    end
end

% Wheel odometry corrects body-forward speed. Lateral wheel speed is not
% independently observable, but contacting wheels weakly anchor lateral speed
% toward the nonslip rolling constraint.
R = eulerToRotationMatrix3D(est.euler);
vBody = R.' * est.velocity;
forwardResSum = 0.0;
forwardCount = 0;
legOdometry = jointToLeg3D(est.jointPositionFiltered, meas.jointVelocity, ...
    p.skeleton.geometry.thighLength);
for i = 1:4
    strongContact = est.contact(i) && meas.footNormalForce(i) > 1.5 * p.contactThreshold;
    if strongContact && isfinite(meas.wheelSpeed(i))
        footMotionBody = legOdometry.velocity(i, :).' + cross(gyro, est.legRel(i, :).');
        forwardMeas = p.wheelRadius * meas.wheelSpeed(i) - footMotionBody(1);
        forwardResSum = forwardResSum + (forwardMeas - vBody(1));
        forwardCount = forwardCount + 1;
    end
end
if forwardCount > 0
    vBody(1) = vBody(1) + p.wheelOdometryCorrectionGain * (forwardResSum / forwardCount) * dt;
    vBody(2) = vBody(2) - 1.0 * vBody(2) * dt;
    est.velocity = R * vBody;
end

% Aggregate pair states used by the jump mode controller. A pair is in
% contact when either physical wheel is firmly loaded.
est.pairContact = [any(est.contact(1:2)); any(est.contact(3:4))];
est.bothContactPairs = all(est.pairContact);

% Publish scalar aliases compatible with the planar controller vocabulary.
est.x = est.position(1);
est.y = est.position(2);
est.z = est.position(3);
est.vx = est.velocity(1);
est.vy = est.velocity(2);
est.vz = est.velocity(3);
est.roll = est.euler(1);
est.pitch = est.euler(2);
est.yaw = est.euler(3);
cosPitch = max(cos(est.euler(2)), 0.2);
yawRateEuler = (sin(est.euler(1)) * est.omega(2) + cos(est.euler(1)) * est.omega(3)) / cosPitch;
pitchRateEuler = -cos(est.euler(1)) * est.omega(2) + sin(est.euler(1)) * est.omega(3);
rollRateEuler = est.omega(1) - sin(est.euler(2)) * yawRateEuler;
est.rollRate = rollRateEuler;
est.pitchRate = pitchRateEuler;
est.yawRate = yawRateEuler;
est.rotationMatrix = eulerToRotationMatrix3D(est.euler);
end

function Rnext = propagateRotationBodyRate(R, omegaBody, dt)
angle = norm(omegaBody) * dt;
if angle < 1e-12
    Rnext = R;
else
    axis = omegaBody / max(norm(omegaBody), 1e-12);
   
    K = [0, -axis(3), axis(2); axis(3), 0, -axis(1); -axis(2), axis(1), 0];
    dR = eye(3) + sin(angle) * K + (1 - cos(angle)) * (K * K);
    Rnext = R * dR;
end
[U, ~, V] = svd(Rnext);
Rnext = U * V.';
if det(Rnext) < 0
    U(:, 3) = -U(:, 3);
    Rnext = U * V.';
end
end

function [rollMeas, pitchMeas, count] = legAttitudeMeasurement(est, groundHeight)
rollMeas = 0.0;
pitchMeas = 0.0;
bestIdx = [];
contactHeights = groundHeight(est.contact);
for h = unique(contactHeights).'
    idx = find(est.contact & abs(groundHeight - h) < 1e-9);
    if numel(idx) > numel(bestIdx)
        bestIdx = idx;
    end
end
count = numel(bestIdx);
if count < 3
    return;
end
% Coplanar feet satisfy pitch*x + roll*y + z = c (small angles). The common
% offset c is solved together with the angles so that a three-foot support
% whose centroid is off the body origin is not biased.
rel = est.legRel(bestIdx, :);
A = [rel(:, 2), rel(:, 1), ones(count, 1)];
b = -rel(:, 3);
sol = A \ b;
rollMeas = sol(1);
pitchMeas = sol(2);
end

function angle = wrapPiLocal(angle)
angle = atan2(sin(angle), cos(angle));
end
