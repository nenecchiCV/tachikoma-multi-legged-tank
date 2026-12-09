function meas = planarMultibodyMeasurement(v, t, p)
%PLANARMULTIBODYMEASUREMENT Convert multibody sensor signals to measurement format.
%   The conversion uses IMU-like body acceleration/rate, joint encoders, wheel
%   encoders, contact-force sensors, and the forward step sensor model. Joint
%   encoders are converted with forward kinematics; no truth-only contact or
%   actuator state enters the returned measurement struct.

if nargin < 3 || isempty(p)
    p = tachikomaFrameParams();
end
if nargin < 2
    t = 0.0;
end

% Raw body order is [x xdot yUp ydot theta omega], followed by accelerations
% at indices 55:57. Positive joint angles are forward from downward vertical.
x = v(1);
theta = v(5);
omega = v(6);
ax = v(55);
ayUp = v(56);

ct = cos(theta);
st = sin(theta);
R = [ct, -st; st, ct];
specificForceWorld = [ax; ayUp + p.g];
imuAccel = R.' * specificForceWorld + p.imuAccelBias + ...
    p.imuAccelNoise * randn(2, 1);
imuGyro = omega + p.imuGyroBias + p.imuGyroNoise * randn;

% Convert relative knee encoder readings to ideal parallel-drive absolute
% knee coordinates, then apply the shared forward-kinematics conversion.
qF = [v(7), v(7) + v(8)];
qR = [v(9), v(9) + v(10)];
qdF = [v(11), v(11) + v(12)];
qdR = [v(14), v(14) + v(15)];
legF = jointToEquivalentLeg(qF, qdF, p.skeleton.geometry.thighLength);
legR = jointToEquivalentLeg(qR, qdR, p.skeleton.geometry.thighLength);

cf = reshape(v(25:36), 3, 4);
normalPair = [cf(2,1) + cf(2,2); cf(2,3) + cf(2,4)];
normalMeas = max(0, normalPair + p.footForceNoise * randn(2, 1));
contact = normalMeas > p.contactThreshold;
wheelRadius = p.skeleton.geometry.wheelRadius;
% Wheel odometry uses the absolute wheel rotation: wheel-encoder relative
% rate plus hip/knee joint rates and the IMU pitch rate. A relative-only
% reading overestimates rolling speed whenever the leg chain articulates.
wheelAbsRate = [v(13) + v(11) + v(12); v(16) + v(14) + v(15)] + imuGyro;
wheelSpeed = -wheelRadius * wheelAbsRate + p.wheelSpeedNoise * randn(2, 1);

meas = struct();
meas.t = t;
meas.imuAccel = imuAccel;
meas.imuGyro = imuGyro;
meas.legLen = [legF.length; legR.length] + p.legLenNoise * randn(2, 1);
meas.legAng = [legF.angle; legR.angle] + p.legAngNoise * randn(2, 1);
meas.legLenRate = [legF.lengthRate; legR.lengthRate] + p.legLenRateNoise * randn(2, 1);
meas.legAngRate = [legF.angleRate; legR.angleRate] + p.legAngRateNoise * randn(2, 1);
meas.normalForce = normalMeas;
meas.contact = contact;
meas.wheelSpeed = wheelSpeed;
meas.wheelValid = contact;

meas.stepValid = false;
meas.stepDist = inf;
meas.stepHeight = 0.0;
sensorX = x + p.stepSensorX;
dist = p.stepX - sensorX;
if dist > 0 && dist < p.stepSensorRange
    meas.stepValid = true;
    meas.stepDist = dist + p.stepDistNoise * randn;
    meas.stepHeight = p.stepHeight + p.stepHeightNoise * randn;
end
end
