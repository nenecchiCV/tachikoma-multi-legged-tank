function est = updateFrameEstimator(est, meas, dt, p)
%UPDATEFRAMEESTIMATOR Sensor-only complementary state estimator.
%   The estimator receives no plant truth. It combines IMU prediction with
%   contact-constrained leg kinematics, wheel odometry, and step sensing.

% Initial bias calibration while the supervisor intentionally holds the
% vehicle stationary. This uses only sensor data and the nominal level pose.
if ~est.calibrated
    expectedAccel = [0; p.g];
    alphaCal = min(1, dt / 0.05);
    est.biasA = est.biasA + alphaCal * ((meas.imuAccel - expectedAccel) - est.biasA);
    est.biasG = est.biasG + alphaCal * (meas.imuGyro - est.biasG);
    est.calibTime = est.calibTime + dt;
    if est.calibTime >= 0.25
        est.calibrated = true;
    end
end

fb = meas.imuAccel - est.biasA;
gyro = meas.imuGyro - est.biasG;

% Filtered leg measurements and derived foot-relative quantities.
tauLen = 0.006;
tauRate = 0.018;
tauRel = 0.012;
for i = 1:2
    est.len(i) = est.len(i) + (meas.legLen(i) - est.len(i)) * dt / (tauLen + dt);
    est.ang(i) = est.ang(i) + (meas.legAng(i) - est.ang(i)) * dt / (tauLen + dt);
    est.lenRate(i) = est.lenRate(i) + (meas.legLenRate(i) - est.lenRate(i)) * dt / (tauRate + dt);
    est.angRate(i) = est.angRate(i) + (meas.legAngRate(i) - est.angRate(i)) * dt / (tauRate + dt);

    relXRaw = meas.legLen(i) * sin(meas.legAng(i));
    relVXRaw = meas.legLenRate(i) * sin(meas.legAng(i)) + ...
        meas.legLen(i) * meas.legAngRate(i) * cos(meas.legAng(i));
    est.relX(i) = est.relX(i) + (relXRaw - est.relX(i)) * dt / (tauRel + dt);
    est.relVX(i) = est.relVX(i) + (relVXRaw - est.relVX(i)) * dt / (tauRate + dt);
end

est.meanLen = mean(est.len);
est.meanLenRate = mean(est.lenRate);

% IMU strapdown prediction.
ct = cos(est.theta);
st = sin(est.theta);
R = [ct, -st; st, ct];
accWorld = R * fb + [0; -p.g];

est.vx = est.vx + accWorld(1) * dt;
est.vz = est.vz + accWorld(2) * dt;
est.x = est.x + est.vx * dt;
est.z = est.z + est.vz * dt;
est.theta = est.theta + gyro * dt;
est.omega = est.omega + (gyro - est.omega) * dt / (0.010 + dt);

% Debounce contact sensors. Off-transition requires a sustained force loss
% so sparse noise cannot falsely terminate boost; on-transition requires a
% shorter sustained interval so touchdown detection stays responsive.
rawContact = meas.contact(:);
for i = 1:2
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
est.bothContacts = all(est.contact);
if est.anyContact
    est.airTime = 0.0;
else
    est.airTime = est.airTime + dt;
end

% Sparse forward step measurement. Between valid samples, propagate the
% distance using the current forward position estimate.
if meas.stepValid
    if isfinite(est.stepDist)
        est.stepDist = est.stepDist + 0.35 * (meas.stepDist - est.stepDist);
        est.stepHeight = est.stepHeight + 0.35 * (meas.stepHeight - est.stepHeight);
    else
        est.stepDist = meas.stepDist;
        est.stepHeight = meas.stepHeight;
    end
    est.stepX = est.x + p.stepSensorX + est.stepDist;
    est.stepConfidence = min(est.stepConfidence + 1, 20);
elseif est.stepConfidence > 0 && isfinite(est.stepX)
    est.stepDist = est.stepX - (est.x + p.stepSensorX);
end
est.stepKnown = est.stepConfidence >= 3 && isfinite(est.stepDist);

% Contact constraints provide vertical position corrections.
zResSum = 0.0;
zCount = 0;
hipX = [p.hipX; -p.hipX];
footGround = zeros(2, 1);
legVertical = zeros(2, 1);

for i = 1:2
    totalAng = est.theta + meas.legAng(i);
    legVertical(i) = meas.legLen(i) * cos(totalAng);
    footRelX = hipX(i) * ct + meas.legLen(i) * sin(totalAng);
    footStepDist = Inf;
    if est.stepKnown && isfinite(est.stepDist)
        % Compare the foot with the step in sensor-relative coordinates. This
        % depends on leg geometry but not on the absolutely estimated body x,
        % which is much less accurate during crouch/boost.
        footStepDist = est.stepDist + p.stepSensorX - footRelX;
    end
    if est.stepKnown && footStepDist < -0.015
        footGround(i) = est.stepHeight;
    else
        footGround(i) = 0.0;
    end

    if est.contact(i)
        zMeas = footGround(i) + legVertical(i) - hipX(i) * sin(est.theta);
        zRes = zMeas - est.z;
        zResSum = zResSum + zRes;
        zCount = zCount + 1;
    end
end

if zCount > 0
    zRes = zResSum / zCount;
    est.z = est.z + 30.0 * zRes * dt;
    est.vz = est.vz + 7.0 * zRes * dt;
    est.zResidual = zRes;
else
    est.zResidual = 0.0;
end

% Wheel odometry corrects forward speed while the corresponding wheel pair
% is rolling on the ground. Leg articulation is small during rolling, so the
% residual is dominated by body speed error.
vxResSum = 0.0;
vxCount = 0;
for i = 1:2
    if est.contact(i) && meas.wheelValid(i)
        vxResSum = vxResSum + (meas.wheelSpeed(i) - est.vx);
        vxCount = vxCount + 1;
    end
end
if vxCount > 0
    est.vx = est.vx + 8.0 * (vxResSum / vxCount) * dt;
end

% Front/rear leg length difference observes pitch whenever both effective
% feet are on the same terrain level.
if est.bothContacts && abs(footGround(1) - footGround(2)) < 1e-6
    sinThetaMeas = (legVertical(1) - legVertical(2)) / (2 * p.hipX);
    sinThetaMeas = min(max(sinThetaMeas, -1), 1);
    thetaMeas = asin(sinThetaMeas);
    thetaRes = thetaMeas - est.theta;
    est.theta = est.theta + 9.0 * thetaRes * dt;
    est.thetaResidual = thetaRes;
else
    est.thetaResidual = 0.0;
end

% Low-acceleration accelerometer tilt is a weak secondary pitch correction.
if est.bothContacts
    fbNorm = norm(fb);
    if abs(fbNorm - p.g) < 1.5
        tiltMeas = asin(min(max(fb(1) / max(fbNorm, 1e-6), -1), 1));
        est.theta = est.theta + 1.5 * (tiltMeas - est.theta) * dt;
    end
end

% Keep the pitch state bounded for numerical hygiene.
est.theta = min(max(est.theta, -1.2), 1.2);
end
