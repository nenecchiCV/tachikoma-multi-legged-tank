function meas = multibody3DMeasurement(v, t, p)
%MULTIBODY3DMEASUREMENT Convert raw 3-D multibody sensor signals to y.
%   This is the sensor model boundary: it uses raw physical sensor channels,
%   adds the configured noise/bias, and returns only the measurement-bus
%   quantities. Joint encoders are converted to ideal knee absolute-angle
%   coordinates. wheelSpeed is angular wheel speed in rad/s; positive values
%   correspond to forward rolling.

if nargin < 3 || isempty(p)
    p = tachikoma3DParams();
end
if nargin < 2
    t = 0.0;
end

Rsim = reshape(v(1:9), 3, 3);
R = simToRobotRotation3D(Rsim);
omegaBody = simToRobotVector3D(v(10:12));
accelWorld = simToRobotVector3D(v(13:15));
pos = simToRobotVector3D(v(16:18));

% The transform sensor measures translational acceleration as a world-frame
% free vector. An accelerometer measures specific force: at rest it reads
% +g upward, while in free fall it reads zero. Form that quantity in world
% coordinates first, then resolve it into the body frame.
specificForceBody = R.' * (accelWorld + [0.0; 0.0; p.g]);
meas = struct();
meas.t = t;
meas.imuAccel = specificForceBody + p.imuAccelBias + p.imuAccelNoise * randn(3, 1);
meas.imuGyro = omegaBody + p.imuGyroBias + p.imuGyroNoise * randn(3, 1);

meas.jointPosition = zeros(4, 3);
meas.jointVelocity = zeros(4, 3);
meas.wheelSpeed = zeros(4, 1);
meas.footNormalForce = zeros(4, 1);
for leg = 1:4
    base = 22 + (leg - 1) * 40;
    roll = v(base);
    hipPitch = v(base + 1);
    kneeRel = v(base + 2);
    rollRate = v(base + 3);
    hipPitchRate = v(base + 4);
    kneeRelRate = v(base + 5);

    meas.jointPosition(leg, :) = [roll, hipPitch, hipPitch + kneeRel] + ...
        p.jointPositionNoise * randn(1, 3);
    meas.jointVelocity(leg, :) = [rollRate, hipPitchRate, hipPitchRate + kneeRelRate] + ...
        p.jointVelocityNoise * randn(1, 3);

    lowerN = simToRobotVector3D(v(base+13:base+15));
    stepN = simToRobotVector3D(v(base+16:base+18));
    normal = max(0, lowerN(3) + stepN(3));
    meas.footNormalForce(leg) = max(0, normal + p.footForceNoise * randn);

    % The wheel axle is the universal-joint y axis after the roll primitive.
    % In body coordinates the zero-roll physical-right axis is -y. Absolute
    % wheel angular velocity is sensed as a vector; projection on this axle
    % gives the rolling encoder speed without confusing leg articulation with
    % wheel spin. Positive surface rolling speed is converted back to rad/s.
    wheelOmegaWorld = simToRobotVector3D(v(base+25:base+27));
    axleBody = [0.0; -cos(roll); -sin(roll)];
    axleWorld = R * axleBody;
    spinRate = dot(wheelOmegaWorld, axleWorld);
    meas.wheelSpeed(leg) = -spinRate + p.wheelSpeedNoise * randn;
end
meas.footContact = meas.footNormalForce > p.contactThreshold;

meas.stepValid = false;
meas.stepDistance = inf;
meas.stepHeight = 0.0;
sensorX = pos(1) + p.stepSensorX;
dist = p.stepX - sensorX;
if dist > 0 && dist < p.stepSensorRange
    meas.stepValid = true;
    meas.stepDistance = dist + p.stepDistNoise * randn;
    meas.stepHeight = p.stepHeight + p.stepHeightNoise * randn;
end
end
