function meas = frameSensorModel(x, info, p, t, stepSample)
%FRAMESENSORMODEL Generate noisy sensor measurements from plant truth.
%   This function is the only plant-side consumer of truth. The returned
%   measurements are the sole state information available to estimation and
%   control.

if nargin < 5
    stepSample = true;
end

geom = info.geom;
R = geom.R;

% IMU specific force in the body frame: f = a - g_world, rotated to body.
specificForceWorld = info.bodyAcc - [0; -p.g];
imuAccel = R.' * specificForceWorld + p.imuAccelBias + ...
    p.imuAccelNoise * randn(2, 1);
imuGyro = geom.omega + p.imuGyroBias + p.imuGyroNoise * randn;

legLenMeas = zeros(2, 1);
legAngMeas = zeros(2, 1);
legLenRateMeas = zeros(2, 1);
legAngRateMeas = zeros(2, 1);

for i = 1:2
    legWorld = geom.legVec(:, i);
    legBody = R.' * legWorld;
    relVelWorld = geom.footVel(:, i) - geom.hipVel(:, i);
    relVelBodyInertial = R.' * relVelWorld;
    rotationalPart = geom.omega * [-legBody(2); legBody(1)];
    legBodyDot = relVelBodyInertial - rotationalPart;

    len = max(norm(legBody), 1e-6);
    lenRate = (legBody.' * legBodyDot) / len;
    angRate = (-legBody(2) * legBodyDot(1) + legBody(1) * legBodyDot(2)) / (len^2);

    legLenMeas(i) = geom.legLen(i) + p.legLenNoise * randn;
    legAngMeas(i) = geom.legAngleBody(i) + p.legAngNoise * randn;
    legLenRateMeas(i) = lenRate + p.legLenRateNoise * randn;
    legAngRateMeas(i) = angRate + p.legAngRateNoise * randn;
end

normalMeas = info.normalForce + p.footForceNoise * randn(2, 1);
contact = normalMeas > p.contactThreshold;
wheelSpeed = [geom.footVel(1, 1); geom.footVel(1, 2)] + ...
    p.wheelSpeedNoise * randn(2, 1);

meas = struct();
meas.t = t;
meas.imuAccel = imuAccel;
meas.imuGyro = imuGyro;
meas.legLen = legLenMeas;
meas.legAng = legAngMeas;
meas.legLenRate = legLenRateMeas;
meas.legAngRate = legAngRateMeas;
meas.normalForce = max(0, normalMeas);
meas.contact = contact;
meas.wheelSpeed = wheelSpeed;
meas.wheelValid = contact;

% Forward step sensor, modeled as a sparse depth/range measurement.
meas.stepValid = false;
meas.stepDist = inf;
meas.stepHeight = 0.0;
if stepSample
    sensorX = x(1) + p.stepSensorX;
    dist = p.stepX - sensorX;
    if dist > 0 && dist < p.stepSensorRange
        meas.stepValid = true;
        meas.stepDist = dist + p.stepDistNoise * randn;
        meas.stepHeight = p.stepHeight + p.stepHeightNoise * randn;
    end
end
end
