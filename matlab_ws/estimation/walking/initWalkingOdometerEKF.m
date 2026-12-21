function ekf = initWalkingOdometerEKF(options)
%INITWALKINGODOMETEREKF Bloesch-2012 style legged odometry filter state.
%   Error-state EKF fusing IMU strapdown with leg-kinematic constraints. The
%   state is the body position, velocity, small-angle attitude error, and the
%   world positions of all four feet; feet are part of the state exactly as
%   in Bloesch 2012 so that stance contacts act as zero-velocity position
%   anchors and the body pose becomes observable without any external
%   reference. All inputs are estimator-interface signals: IMU, encoders,
%   contact probabilities. Truth terrain or plant states never enter.

arguments
    options.skeleton struct = tachikomaSkeletonParams()
    options.initialPosition (3, 1) double = [0.0; 0.0; 0.34]
    options.initialEuler (3, 1) double = [0.0; 0.0; 0.0]
    options.sigmaGyro (1, 1) double = 0.01
    options.sigmaAccel (1, 1) double = 0.05
    options.sigmaGyroBias (1, 1) double = 1e-4
    options.sigmaAccelBias (1, 1) double = 1e-3
    options.sigmaFootSlip (1, 1) double = 0.5
    options.sigmaEncoderFoot (1, 1) double = 4e-3
    options.initialPositionStd (1, 1) double = 0.02
    options.initialVelocityStd (1, 1) double = 0.05
    options.initialAttitudeStdDeg (1, 1) double = 2.0
    options.initialFootStd (1, 1) double = 0.01
    options.initialJointPosition (4, 3) double = [0.0, deg2rad(15), deg2rad(55); ...
        0.0, deg2rad(15), deg2rad(55); 0.0, deg2rad(15), deg2rad(55); 0.0, deg2rad(15), deg2rad(55)]
end

% State layout (error-state dynamics driven through a nominal strapdown):
%   x = [pos(3); vel(3); attErrSmallAngle(3); footWorld_i(3) x 4]
n = 9 + 12;
ekf = struct();
ekf.position = options.initialPosition(:);
ekf.velocity = zeros(3, 1);
ekf.euler = options.initialEuler(:);
ekf.gyroBias = zeros(3, 1);
ekf.accelBias = zeros(3, 1);
ekf.footWorld = zeros(4, 3);
g = options.skeleton.geometry;
% Compute initial foot positions in the world frame from the initial body
% pose and the known joint configuration via forward kinematics. The robot
% is assumed standing at startup, so encoder FK gives true foot positions.
R0 = eulerToRotationMatrix3D(options.initialEuler);
legKin0 = jointToLeg3D(options.initialJointPosition, zeros(4, 3), g.thighLength);
for leg = 1:4
    hipOffset = [g.hipPositions(leg, 1:2), 0.0].';
    footBody = hipOffset + legKin0.position(leg, :).';
    ekf.footWorld(leg, :) = (options.initialPosition(:) + R0 * footBody).';
end
ekf.covariance = diag([repmat(options.initialPositionStd^2, 1, 3), ...
    repmat(options.initialVelocityStd^2, 1, 3), ...
    repmat(deg2rad(options.initialAttitudeStdDeg)^2, 1, 3), ...
    repmat(options.initialFootStd^2, 1, 12)]);
ekf.sigmaGyro = options.sigmaGyro;
ekf.sigmaAccel = options.sigmaAccel;
ekf.sigmaFootSlip = options.sigmaFootSlip;
ekf.sigmaEncoderFoot = options.sigmaEncoderFoot;
ekf.skeleton = options.skeleton;
ekf.time = 0.0;
end
