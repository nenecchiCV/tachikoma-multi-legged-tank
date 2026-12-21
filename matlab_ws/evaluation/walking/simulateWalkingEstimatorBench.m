function [errPos, errVel, errEuler] = simulateWalkingEstimatorBench(options)
%SIMULATEWALKINGESTIMATORBENCH Synthetic crawl-driven legged odometry bench.
%   Generates kinematically consistent crawl-walking sensor data (IMU and
%   encoders derived from a truth trajectory with gait-scheduled swing feet)
%   and returns the EKF error time series. Shared by walkingEstimatorTest
%   and the Stage-2 validation evidence export (issue #49). Sensor noise is
%   reproducible through the fixed rng seed inside the bench.

arguments
    options.noise logical = true
    options.oscillation logical = true
end
skeleton = tachikomaSkeletonParams();
g = skeleton.geometry;
L = g.thighLength;
vx = 0.10;
qAll0 = repmat([0, deg2rad(15), deg2rad(55)], 4, 1);
legKin0 = jointToLeg3D(qAll0, zeros(4, 3), L);
ekf = initWalkingOdometerEKF('initialJointPosition', qAll0);
ekf.velocity = [vx; 0; 0];
footWorld = ekf.footWorld;
groundZ = footWorld(1, 3);

gp = tachikomaGaitParams('crawl');
sched = initGaitScheduler(gp);
strideLen = gp.strideLength;
legAnchored = true(4, 1);
swingStartPos = zeros(4, 3);
swingTargetPos = zeros(4, 3);

if options.noise
    rng(42);
    noiseGyro = 0.002;
    noiseAccel = 0.02;
    noiseEnc = 0.001;
else
    noiseGyro = 0.0;
    noiseAccel = 0.0;
    noiseEnc = 0.0;
end

dt = 0.001;
steps = 3000;
errPos = zeros(steps, 3);
errVel = zeros(steps, 3);
errEuler = zeros(steps, 3);
for k = 1:steps
    t = (k - 1) * dt;
    bodyPosTrue = [vx * t; 0; 0.34];
    bodyVelTrue = [vx; 0; 0];
    if options.oscillation
        bodyEulerTrue = [0.015 * sin(2 * pi * 1.0 * t); 0.010 * cos(2 * pi * 0.8 * t); 0.0];
    else
        bodyEulerTrue = [0; 0; 0];
    end
    Rtrue = eulerToRotationMatrix3D(bodyEulerTrue);
    if options.oscillation
        gyroTrue = [0.015 * 2 * pi * cos(2 * pi * t); -0.010 * 2 * pi * 0.8 * sin(2 * pi * 0.8 * t); 0.0];
    else
        gyroTrue = [0; 0; 0];
    end

    [sched, schedOut] = updateGaitScheduler(sched, dt);
    for leg = 1:4
        if schedOut.inSwing(leg)
            if legAnchored(leg)
                legAnchored(leg) = false;
                swingStartPos(leg, :) = footWorld(leg, :);
                swingTargetPos(leg, :) = footWorld(leg, :) + [strideLen, 0, 0];
            end
            swProg = schedOut.swingProgress(leg);
            xy = swingStartPos(leg, 1:2) + swProg * (swingTargetPos(leg, 1:2) - swingStartPos(leg, 1:2));
            z = groundZ + gp.stepHeight * sin(pi * swProg);
            footWorld(leg, :) = [xy, z];
        else
            if ~legAnchored(leg)
                legAnchored(leg) = true;
                footWorld(leg, 3) = groundZ;
            end
        end
    end
    jointPosTrue = zeros(4, 3);
    for leg = 1:4
        footBody = Rtrue' * (footWorld(leg, :).' - bodyPosTrue);
        hipCentered = footBody - [g.hipPositions(leg, 1:2), 0].';
        jointPosTrue(leg, :) = walkingBenchIk(hipCentered.', L);
    end

    meas = struct( ...
        'imuAccel', Rtrue' * [0; 0; 9.80665] + noiseAccel * randn(3, 1), ...
        'imuGyro', gyroTrue + noiseGyro * randn(3, 1), ...
        'jointPosition', jointPosTrue + noiseEnc * randn(4, 3), ...
        'contactProbability', double(schedOut.scheduledContact));
    [ekf, ~] = updateWalkingOdometerEKF(ekf, meas, dt);
    errPos(k, :) = (ekf.position - bodyPosTrue).';
    errVel(k, :) = (ekf.velocity - bodyVelTrue).';
    errEuler(k, :) = rad2deg((ekf.euler - bodyEulerTrue).');
end
end
