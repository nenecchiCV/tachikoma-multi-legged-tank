classdef frameEstimator3DTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testStaticHeightConvergence(testCase)
            p = tachikoma3DParams();
            zTrue = 0.35;
            meas = syntheticContactMeasurement3D(p, zTrue, zeros(3, 1), true(4, 1));
            est = initFrameEstimator3D(p);
            dt = 0.001;
            err = zeros(3000, 1);
            for k = 1:numel(err)
                est = updateFrameEstimator3D(est, meas, dt, p);
                err(k) = est.z - zTrue;
            end
            rmse = sqrt(mean(err(500:end).^2));
            testCase.verifyLessThanOrEqual(rmse, 0.012);
            testCase.verifyLessThanOrEqual(abs(err(end)), 0.002);
            testCase.verifyLessThanOrEqual(abs(est.roll), 0.01);
            testCase.verifyLessThanOrEqual(abs(est.pitch), 0.01);
        end

        function testRollPitchObservability(testCase)
            p = tachikoma3DParams();
            eulerTrue = [0.10; 0.06; 0.0];
            meas = syntheticContactMeasurement3D(p, 0.31, eulerTrue, true(4, 1));
            est = initFrameEstimator3D(p);
            dt = 0.001;
            for k = 1:3000
                est = updateFrameEstimator3D(est, meas, dt, p);
            end
            testCase.verifyLessThanOrEqual(abs(est.roll - eulerTrue(1)), 0.035);
            testCase.verifyLessThanOrEqual(abs(est.pitch - eulerTrue(2)), 0.025);
            testCase.verifyLessThanOrEqual(abs(est.z - 0.31), 0.005);
        end

        function testDynamicTrajectoryHeightAndAttitude(testCase)
            p = tachikoma3DParams();
            est = initFrameEstimator3D(p);
            dt = 0.001;
            nStep = 2000;
            zErr = zeros(nStep, 1);
            rollErr = zeros(nStep, 1);
            pitchErr = zeros(nStep, 1);
            zTrue = zeros(nStep, 1);
            for k = 1:nStep
                t = (k - 1) * dt;
                [meas, truth] = dynamicContactMeasurement3D(p, t, dt);
                est = updateFrameEstimator3D(est, meas, dt, p);
                zErr(k) = est.z - truth.z;
                rollErr(k) = est.roll - truth.euler(1);
                pitchErr(k) = est.pitch - truth.euler(2);
                zTrue(k) = truth.z;
            end
            evalIdx = 500:nStep;
            zRmse = sqrt(mean(zErr(evalIdx).^2));
            rollRmse = sqrt(mean(rollErr(evalIdx).^2));
            pitchRmse = sqrt(mean(pitchErr(evalIdx).^2));
            testCase.verifyGreaterThan(max(zTrue) - min(zTrue), 0.03);
            testCase.verifyLessThanOrEqual(zRmse, 0.012);
            testCase.verifyLessThanOrEqual(rollRmse, 0.035);
            testCase.verifyLessThanOrEqual(pitchRmse, 0.030);
        end

        function testContactLossAndYawIntegration(testCase)
            p = tachikoma3DParams();
            meas = syntheticContactMeasurement3D(p, 0.31, zeros(3, 1), true(4, 1));
            est = initFrameEstimator3D(p);
            dt = 0.001;
            for k = 1:400
                est = updateFrameEstimator3D(est, meas, dt, p);
            end
            yawRate = 0.20;
            meas.footNormalForce = zeros(4, 1);
            meas.footContact = false(4, 1);
            meas.imuGyro = [0.0; 0.0; yawRate] + p.imuGyroBias;
            for k = 1:200
                est = updateFrameEstimator3D(est, meas, dt, p);
            end
            testCase.verifyFalse(est.anyContact);
            testCase.verifyGreaterThan(est.airTime, 0.15);
            testCase.verifyEqual(est.yaw, yawRate * 0.2, AbsTol=0.015);
        end

        function testWheelOdometrySubtractsLegArticulation(testCase)
            p = tachikoma3DParams();
            meas = syntheticContactMeasurement3D(p, 0.31, zeros(3, 1), true(4, 1));
            leg = jointToLeg3D(meas.jointPosition, zeros(4, 3), p.skeleton.geometry.thighLength);
            footMotionX = 0.12;
            truthVx = 0.25;
            qdot = zeros(4, 3);
            for i = 1:4
                qdot(i, :) = (leg.jacobian(:, :, i) \ [footMotionX; 0.0; 0.0]).';
            end
            meas.jointVelocity = qdot;
            meas.wheelSpeed(:) = (truthVx + footMotionX) / p.wheelRadius;
            est = initFrameEstimator3D(p);
            est.calibrated = true;
            est.biasA = p.imuAccelBias;
            est.biasG = p.imuGyroBias;
            dt = 0.001;
            for k = 1:500
                est = updateFrameEstimator3D(est, meas, dt, p);
            end
            testCase.verifyEqual(est.vx, truthVx, AbsTol=0.03);
        end

        function testWheelOdometrySubtractsPitchRateMotion(testCase)
            p = tachikoma3DParams();
            meas = syntheticContactMeasurement3D(p, 0.31, zeros(3, 1), true(4, 1));
            pitchRate = 0.40;
            truthVx = 0.30;
            meas.imuGyro = [0.0; -pitchRate; 0.0] + p.imuGyroBias;
            leg = jointToLeg3D(meas.jointPosition, zeros(4, 3), p.skeleton.geometry.thighLength);
            legRel = leg.position + p.skeleton.geometry.hipPositions;
            rotationalX = pitchRate * abs(legRel(:, 3));
            meas.wheelSpeed = (truthVx + rotationalX) / p.wheelRadius;
            est = initFrameEstimator3D(p);
            est.calibrated = true;
            est.biasA = p.imuAccelBias;
            est.biasG = p.imuGyroBias;
            est.velocity(1) = truthVx;
            dt = 0.001;
            for k = 1:20
                est = updateFrameEstimator3D(est, meas, dt, p);
            end
            testCase.verifyEqual(est.vx, truthVx, AbsTol=0.005);
        end

        function testVectorWrapperRoundTrip(testCase)
            p = tachikoma3DParams();
            meas = syntheticContactMeasurement3D(p, 0.31, zeros(3, 1), true(4, 1));
            meas.t = 0.0;
            measVec = slPackFrameMeasurement3D(meas);
            estVec = slPackFrameEstimator3D(initFrameEstimator3D(p));
            out = slEstimator3DVector([estVec; measVec]);
            testCase.verifySize(out, [105, 1]);
            testCase.verifyTrue(all(isfinite(out)));
            unpacked = slUnpackFrameEstimator3D(out);
            testCase.verifyEqual(unpacked.jointPosition, meas.jointPosition, AbsTol=1e-3);
        end

        function testNoTruthInputAudit(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            report = audit_3d_signal_separation(rootDir);
            testCase.verifyTrue(report.passed, strjoin(report.violations, newline));
        end
    end
end

function meas = syntheticContactMeasurement3D(p, zEffective, euler, contactMask)
% Generate encoder/IMU/contact measurements consistent with a level-contact pose.
g = p.skeleton.geometry;
R = eulerToRotationMatrix3D(euler);
q = zeros(4, 3);
for i = 1:4
    footWorldRel = [g.hipPositions(i, 1); g.hipPositions(i, 2); -zEffective];
    footBodyRel = R.' * footWorldRel;
    legBody = footBodyRel - g.hipPositions(i, :).';
    elbowSign = sign(g.hipPositions(i, 1));
    q(i, :) = legInverseKinematics3D(legBody.', g.thighLength, elbowSign);
end
meas = struct();
meas.t = 0.0;
meas.imuAccel = R.' * [0.0; 0.0; p.g] + p.imuAccelBias;
meas.imuGyro = p.imuGyroBias;
meas.jointPosition = q;
meas.jointVelocity = zeros(4, 3);
meas.wheelSpeed = zeros(4, 1);
meas.footNormalForce = double(contactMask) * (p.skeleton.massFrame * p.g / 4);
meas.footContact = logical(contactMask);
meas.stepDistance = inf;
meas.stepHeight = 0.0;
meas.stepValid = false;
end

function [meas, truth] = dynamicContactMeasurement3D(p, t, dt)
% Hand-made level-contact trajectory with vertical, roll, and pitch motion.
wz = 2 * pi * 0.50;
wr = 2 * pi * 0.35;
wp = 2 * pi * 0.45;
z = 0.31 + 0.020 * sin(wz * t);
zd = 0.020 * wz * cos(wz * t);
zdd = -0.020 * wz^2 * sin(wz * t);
roll = 0.060 * sin(wr * t);
rollRate = 0.060 * wr * cos(wr * t);
pitch = 0.040 * sin(wp * t);
pitchRate = 0.040 * wp * cos(wp * t);
yawRate = 0.0;
euler = [roll; pitch; 0.0];
R = eulerToRotationMatrix3D(euler);

q = inversePoseMeasurement3D(p, z, euler);
qNext = inversePoseMeasurement3D(p, z + zd * dt, euler + [rollRate; pitchRate; 0.0] * dt);
qdot = (qNext - q) / dt;
omegaBody = [rollRate + sin(pitch) * yawRate; ...
    -cos(roll) * pitchRate + sin(roll) * cos(pitch) * yawRate; ...
    sin(roll) * pitchRate + cos(roll) * cos(pitch) * yawRate];

meas = struct();
meas.t = t;
meas.imuAccel = R.' * ([0.0; 0.0; zdd] + [0.0; 0.0; p.g]) + p.imuAccelBias;
meas.imuGyro = omegaBody + p.imuGyroBias;
meas.jointPosition = q;
meas.jointVelocity = qdot;
meas.wheelSpeed = zeros(4, 1);
meas.footNormalForce = repmat(p.skeleton.massFrame * p.g / 4, 4, 1);
meas.footContact = true(4, 1);
meas.stepDistance = inf;
meas.stepHeight = 0.0;
meas.stepValid = false;
truth = struct('z', z, 'vz', zd, 'euler', euler);
end

function q = inversePoseMeasurement3D(p, zEffective, euler)
g = p.skeleton.geometry;
R = eulerToRotationMatrix3D(euler);
q = zeros(4, 3);
for i = 1:4
    footWorldRel = [g.hipPositions(i, 1); g.hipPositions(i, 2); -zEffective];
    footBodyRel = R.' * footWorldRel;
    legBody = footBodyRel - g.hipPositions(i, :).';
    q(i, :) = legInverseKinematics3D(legBody.', g.thighLength, sign(g.hipPositions(i, 1)));
end
end
