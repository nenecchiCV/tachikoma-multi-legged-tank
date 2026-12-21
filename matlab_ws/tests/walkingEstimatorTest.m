function tests = walkingEstimatorTest
%WALKINGESTIMATORTEST Unit tests for the walking estimation layer (issue #49).
%   Validates the Bloesch-style legged odometry EKF, the probabilistic
%   contact fusion, and the terrain plane estimation using synthetic sensor
%   data generated from kinematically consistent truth trajectories.
tests = functiontests(localfunctions);
end

function testEKFStationaryConvergence(testCase)
% Stationary standing with noise: the EKF must hold position and attitude
% essentially exactly since all four feet are anchored.
skeleton = tachikomaSkeletonParams();
qAll = repmat([0, deg2rad(15), deg2rad(55)], 4, 1);
Rtrue = eye(3);
ekf = initWalkingOdometerEKF('initialJointPosition', qAll);

rng(10);
noiseGyro = 0.002;
noiseAccel = 0.02;
noiseEnc = 0.001;
dt = 0.001;
steps = 2000;
errPos = zeros(steps, 3);
errEuler = zeros(steps, 3);
for k = 1:steps
    meas = struct( ...
        'imuAccel', Rtrue' * [0; 0; 9.80665] + noiseAccel * randn(3, 1), ...
        'imuGyro', noiseGyro * randn(3, 1), ...
        'jointPosition', qAll + noiseEnc * randn(4, 3), ...
        'contactProbability', ones(4, 1));
    [ekf, ~] = updateWalkingOdometerEKF(ekf, meas, dt);
    errPos(k, :) = ekf.position.';
    errEuler(k, :) = rad2deg(ekf.euler.');
end
truePos = [0; 0; 0.34];
posErr = errPos - truePos.';
verifyLessThan(testCase, rms(posErr(:, 1)), 0.001, 'stationary x RMS');
verifyLessThan(testCase, rms(posErr(:, 3)), 0.001, 'stationary z RMS');
verifyLessThan(testCase, max(abs(errEuler(:, 1))), 0.1, 'stationary roll max');
verifyLessThan(testCase, max(abs(errEuler(:, 2))), 0.1, 'stationary pitch max');
end

function testEKFWalkingAccuracy(testCase)
% Crawl walking at 0.10 m/s with sensor noise and attitude oscillation.
% The EKF must track position, velocity, and attitude within tolerances
% derived from the GA1/GA2 control requirements (estimation 3-5x tighter).
[errPos, errVel, errEuler] = runWalkingBench('noise', true, 'oscillation', true);

ss = 1001:size(errPos, 1); % steady-state after initial transient
verifyLessThan(testCase, rms(errPos(ss, 1)), 0.005, 'walking x pos RMS');
verifyLessThan(testCase, rms(errPos(ss, 2)), 0.005, 'walking y pos RMS');
verifyLessThan(testCase, rms(errPos(ss, 3)), 0.003, 'walking z pos RMS');
verifyLessThan(testCase, rms(errVel(ss, 1)), 0.015, 'walking x vel RMS');
verifyLessThan(testCase, rms(errVel(ss, 2)), 0.015, 'walking y vel RMS');
verifyLessThan(testCase, rms(errEuler(ss, 1)), 1.0, 'walking roll RMS deg');
verifyLessThan(testCase, rms(errEuler(ss, 2)), 0.5, 'walking pitch RMS deg');
verifyLessThan(testCase, rms(errEuler(ss, 3)), 0.5, 'walking yaw RMS deg');
end

function testEKFNoiseFreeConsistency(testCase)
% Without sensor noise the EKF must converge to near-zero error, proving
% the filter structure is correct (not just noise-limited).
[errPos, ~, errEuler] = runWalkingBench('noise', false, 'oscillation', false);
ss = 1001:size(errPos, 1);
verifyLessThan(testCase, rms(errPos(ss, 1)), 1e-3, 'noise-free x RMS');
verifyLessThan(testCase, rms(errPos(ss, 3)), 1e-3, 'noise-free z RMS');
verifyLessThan(testCase, rms(errEuler(ss, 1)), 0.2, 'noise-free roll RMS');
end

function testContactDetectionLatency(testCase)
% Measure the latency between actual touchdown and detection. Must be
% under 15 ms for swing trajectory adaptation.
[latency, falsePositives, accuracy] = runContactBench();
verifyLessThan(testCase, latency.mean, 15.0, 'mean touchdown latency ms');
verifyLessThan(testCase, latency.max, 30.0, 'max touchdown latency ms');
verifyEqual(testCase, falsePositives, 0, 'false positive touchdowns');
verifyGreaterThan(testCase, accuracy, 0.90, 'contact accuracy');
end

function testContactProbabilityRange(testCase)
% Contact probability must stay in [0, 1] and respond to load changes.
cpState = initContactProbability();
gaitInfo = struct('scheduledContact', true(4, 1), 'swingProgress', zeros(4, 1), ...
    'timeToSwingEnd', zeros(4, 1));
meas = struct('footNormalForce', [15; 15; 15; 15]);
for k = 1:100
    [cpState, out] = updateContactProbability(cpState, meas, gaitInfo, 0.001);
end
verifyGreaterThanOrEqual(testCase, out.probability, zeros(4, 1), 'probability lower bound');
verifyLessThanOrEqual(testCase, out.probability, ones(4, 1), 'probability upper bound');
verifyGreaterThan(testCase, out.probability, 0.8 * ones(4, 1), 'high load probability');
verifyTrue(testCase, all(out.contact), 'binary contact under load');

% remove load — probability must drop
meas.footNormalForce = zeros(4, 1);
gaitInfo.scheduledContact = false(4, 1);
gaitInfo.swingProgress = 0.5 * ones(4, 1);
for k = 1:200
    [cpState, out] = updateContactProbability(cpState, meas, gaitInfo, 0.001);
end
verifyLessThan(testCase, out.probability, 0.3 * ones(4, 1), 'no load probability');
end

function testEarlyLateContactEvents(testCase)
% Early contact: contact detected while scheduled in swing → earlyContact.
% Late contact: no contact when swing complete → lateContact.
cpState = initContactProbability();
% force contact state true
cpState.logOdds = 5 * ones(4, 1);
cpState.binaryContact = true(4, 1);
meas = struct('footNormalForce', [15; 15; 15; 15]);

% leg 1 in mid-swing with contact → early
gaitInfo = struct('scheduledContact', [false; true; true; true], ...
    'swingProgress', [0.5; 0; 0; 0], 'timeToSwingEnd', zeros(4, 1));
[~, out] = updateContactProbability(cpState, meas, gaitInfo, 0.001);
verifyTrue(testCase, out.earlyContact(1), 'early contact detection');
verifyFalse(testCase, out.earlyContact(2), 'no false early on stance leg');

% leg 1 swing complete but no contact → late
cpState.logOdds = -5 * ones(4, 1);
cpState.binaryContact = false(4, 1);
meas.footNormalForce = zeros(4, 1);
gaitInfo.swingProgress = [1.0; 0; 0; 0];
[~, out] = updateContactProbability(cpState, meas, gaitInfo, 0.001);
verifyTrue(testCase, out.lateContact(1), 'late contact detection');
end

function testTerrainPlaneEstimation(testCase)
% Flat ground: plane normal must be vertical, inclination near zero.
rng(5);
footWorld = [0.4, 0.13, 0.0; 0.4, -0.13, 0.0; 0.04, 0.13, 0.0; 0.04, -0.13, 0.0];
contactProb = ones(4, 1);
plane = estimateLocalTerrainPlane(footWorld, contactProb);
verifyTrue(testCase, plane.valid, 'plane valid with 4 feet');
verifyLessThan(testCase, plane.inclinationDeg, 0.1, 'flat inclination');
verifyEqual(testCase, plane.footCount, 4, 'all feet included');

% inclined plane: 5 degrees
inclinAngle = deg2rad(5);
footWorld(:, 3) = footWorld(:, 1) * tan(inclinAngle);
plane = estimateLocalTerrainPlane(footWorld, contactProb);
verifyLessThan(testCase, abs(plane.inclinationDeg - 5.0), 0.5, 'inclined plane angle');

% fewer than 3 contact feet → plane invalid but mean height available
contactProb = [1; 1; 0; 0];
plane = estimateLocalTerrainPlane(footWorld, contactProb);
verifyFalse(testCase, plane.valid, 'two feet cannot define plane');
verifyEqual(testCase, plane.footCount, 2, 'two feet counted');
end

function testWalkingEstimatorIntegration(testCase)
% Full chain: updateWalkingEstimator composes EKF + contact fusion +
% terrain plane. Outputs must include all required fields.
est = initWalkingEstimator();
qAll = repmat([0, deg2rad(15), deg2rad(55)], 4, 1);
meas = struct( ...
    'imuAccel', [0; 0; 9.80665], ...
    'imuGyro', [0; 0; 0], ...
    'jointPosition', qAll, ...
    'footNormalForce', [15; 15; 15; 15]);
gaitInfo = struct('scheduledContact', true(4, 1), 'swingProgress', zeros(4, 1), ...
    'timeToSwingEnd', zeros(4, 1));
[est, out] = updateWalkingEstimator(est, meas, gaitInfo, 0.001);

verifyTrue(testCase, isfield(out, 'position'), 'has position');
verifyTrue(testCase, isfield(out, 'velocity'), 'has velocity');
verifyTrue(testCase, isfield(out, 'euler'), 'has euler');
verifyTrue(testCase, isfield(out, 'footWorld'), 'has footWorld');
verifyTrue(testCase, isfield(out, 'contactProbability'), 'has contactProbability');
verifyTrue(testCase, isfield(out, 'contact'), 'has contact');
verifyTrue(testCase, isfield(out, 'earlyContact'), 'has earlyContact');
verifyTrue(testCase, isfield(out, 'lateContact'), 'has lateContact');
verifyTrue(testCase, isfield(out, 'terrainPlane'), 'has terrainPlane');
verifyEqual(testCase, size(out.position), [3, 1], 'position shape');
verifyEqual(testCase, size(out.footWorld), [4, 3], 'footWorld shape');
verifyEqual(testCase, size(out.contactProbability), [4, 1], 'cp shape');
end

% === shared bench utilities ================================================

function [errPos, errVel, errEuler] = runWalkingBench(options)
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
        jointPosTrue(leg, :) = benchIK(hipCentered.', L);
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

function [latency, falsePositives, accuracy] = runContactBench()
% Run contact fusion over a walking cycle and measure detection latency.
cpState = initContactProbability();
gp = tachikomaGaitParams('crawl');
sched = initGaitScheduler(gp);
rng(42);
dt = 0.001;
steps = 3000;
contactTrue = false(steps, 4);
contactEst = false(steps, 4);
for k = 1:steps
    [sched, schedOut] = updateGaitScheduler(sched, dt);
    contactTrue(k, :) = schedOut.scheduledContact.';
    load = zeros(4, 1);
    for leg = 1:4
        if schedOut.scheduledContact(leg)
            load(leg) = 15.0 + 0.5 * randn;
        else
            load(leg) = 0.3 * rand + 0.1 * randn;
        end
        load(leg) = max(load(leg), 0.0);
    end
    meas = struct('footNormalForce', load);
    gaitInfo = struct('scheduledContact', schedOut.scheduledContact, ...
        'swingProgress', schedOut.swingProgress, 'timeToSwingEnd', schedOut.timeToSwingEnd);
    [cpState, out] = updateContactProbability(cpState, meas, gaitInfo, dt);
    contactEst(k, :) = out.contact.';
end

accuracy = mean(sum(contactTrue == contactEst, 1) / steps);
latencies = [];
falsePositives = 0;
for leg = 1:4
    trueDown = find(diff(double(contactTrue(:, leg))) == 1);
    estDown = find(diff(double(contactEst(:, leg))) == 1);
    for i = 1:numel(trueDown)
        td = trueDown(i);
        later = estDown(estDown >= td & estDown < td + 100);
        if ~isempty(later)
            latencies(end+1) = (later(1) - td) * dt * 1000; %#ok<AGROW>
        end
    end
    for i = 1:numel(estDown)
        ed = estDown(i);
        if ~any(abs(trueDown - ed) < 50)
            falsePositives = falsePositives + 1;
        end
    end
end
latency = struct('mean', mean(latencies), 'max', max(latencies), 'count', numel(latencies));
end

function q = benchIK(target, L)
%BENCHIK Newton-Raphson IK for the 3-DOF leg.
q = [0, deg2rad(15), deg2rad(55)];
for iter = 1:50
    lk = jointToLeg3D(q, [0 0 0], L);
    err = target(:).' - lk.position;
    if norm(err) < 1e-10
        break;
    end
    J = lk.jacobian;
    q = q + (pinv(J) * err.').';
end
end
