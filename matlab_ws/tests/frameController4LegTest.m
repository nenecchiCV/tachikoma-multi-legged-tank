classdef frameController4LegTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testSymmetricPairCommandRegression(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp4 = tachikomaController4LegParams('multibody');
            cp4.wheelKi = 0.0;
            cp4.wheelFrictionFFGain = 0.0;
            cp4.wheelCoulombForceTotal = 0.0;
            cp4.wheelViscousForceTotal = 0.0;
            cp4.vDesAccelMax = Inf;
            cp4.vDesDecelMax = Inf;
            cp4.useWorldAlignedStanceFeet = false;
            cp4.useRealArmPitchDistribution = false;
            cp2 = tachikomaControllerParams('multibody');
            est3 = nominalEstimatorState3D(p3);
            ctrl4 = initFrameController4Leg(cp4);
            [~, cmd] = updateFrameController4Leg(ctrl4, est3, 0.001, pf, cp4);

            estPlanar = planarEquivalentTestState(est3);
            ctrlPlanar = initFrameController(cp2);
            [~, uPlanar] = updateFrameController(ctrlPlanar, estPlanar, 0.001, pf, cp2);

            pairSum = [sum(cmd.extensionForce(1:2)); sum(cmd.extensionForce(3:4)); ...
                sum(cmd.horizontalForce(1:2)); sum(cmd.horizontalForce(3:4)); ...
                sum(cmd.wheelForce(1:2)); sum(cmd.wheelForce(3:4))];
            testCase.verifyEqual(cmd.pairCommand, uPlanar, AbsTol=1e-12);
            testCase.verifyEqual(pairSum, uPlanar, AbsTol=1e-12);
        end

        function testSpeedReferenceRampAndIntegral(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            ctrl = initFrameController4Leg(cp);
            [ctrl, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);

            testCase.verifyEqual(ctrl.planar.vDes, 0.001, AbsTol=1e-12);
            testCase.verifyGreaterThan(sum(cmd.wheelForce), 0.0);
            testCase.verifyLessThan(sum(cmd.wheelForce), 5.0);

            for k = 1:100
                [ctrl, ~] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);
            end
            testCase.verifyGreaterThan(ctrl.planar.wheelInt, 0.0);
            testCase.verifyGreaterThan(ctrl.planar.vDes, 0.09);
        end

        function testRealArmPitchDistribution(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.pitch = 0.10;
            est.euler(2) = 0.10;
            ctrl = initFrameController4Leg(cp);
            [~, cmd, info] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);

            testCase.verifyTrue(info.armDistribution.applied);
            testCase.verifyGreaterThan(info.armDistribution.frontArm, 0.20);
            testCase.verifyGreaterThan(info.armDistribution.rearArm, -0.16);
            testCase.verifyLessThan(cmd.pairCommand(1), info.pairCommandPlanar(1));
            testCase.verifyGreaterThan(cmd.pairCommand(2), info.pairCommandPlanar(2));
            testCase.verifyEqual(sum(cmd.pairCommand(1:2)), sum(info.pairCommandPlanar(1:2)), AbsTol=1e-12);
        end

        function testWorldAlignedStanceFootTarget(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.pitch = 0.10;
            est.euler(2) = 0.10;
            ctrl = initFrameController4Leg(cp);
            [~, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);

            testCase.verifyLessThan(cmd.pairCommand(3), 0.0);
            testCase.verifyLessThan(cmd.pairCommand(4), 0.0);
        end

        function testRollRestorativeDistribution(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.roll = 0.10;
            ctrl = initFrameController4Leg(cp);
            [~, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);

            testCase.verifyGreaterThan(cmd.extensionForce(2), cmd.extensionForce(1));
            testCase.verifyGreaterThan(cmd.extensionForce(4), cmd.extensionForce(3));
            testCase.verifyEqual(sum(cmd.extensionForce(1:2)), cmd.pairCommand(1), AbsTol=1e-12);
            testCase.verifyEqual(sum(cmd.extensionForce(3:4)), cmd.pairCommand(2), AbsTol=1e-12);
        end

        function testRollLateralContactWeighting(testCase)
            p3 = tachikoma3DParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.roll = 0.10;
            est.rollRate = 0.0;
            est.contact = [true; false; true; false];
            dist = distributePairCommand4Leg(zeros(6, 1), est, cp);

            testCase.verifyGreaterThan(dist.lateralRollForceCommand, 0.0);
            testCase.verifyGreaterThan(dist.lateralForce(1), 0.0);
            testCase.verifyGreaterThan(dist.lateralForce(3), 0.0);
            testCase.verifyEqual(dist.lateralForce(2), 0.0, AbsTol=1e-12);
            testCase.verifyEqual(dist.lateralForce(4), 0.0, AbsTol=1e-12);
            testCase.verifyEqual(sum(dist.lateralForce), dist.lateralRollForceCommand, AbsTol=1e-12);
        end

        function testPerLegFlightDistribution(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.contact(:) = false;
            est.pairContact(:) = false;
            est.anyContact = false;
            est.allContacts = false;
            est.bothContactPairs = false;
            est.airTime = 0.20;
            est.legLen = [0.20; 0.24; 0.20; 0.24];
            est.legLenRate = zeros(4, 1);
            est.legForward = [0.02; 0.06; 0.02; 0.06];
            est.legForwardRate = zeros(4, 1);
            ctrl = initFrameController4Leg(cp);
            ctrl.planar.mode = cp.modeFlight;
            ctrl.planar.tMode = 0.20;

            [ctrl, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);

            testCase.verifyEqual(ctrl.mode, cp.modeFlight);
            testCase.verifyGreaterThan(cmd.extensionForce(1), cmd.extensionForce(2));
            testCase.verifyGreaterThan(cmd.extensionForce(3), cmd.extensionForce(4));
            testCase.verifyGreaterThan(cmd.horizontalForce(1), cmd.horizontalForce(2));
            testCase.verifyGreaterThan(cmd.horizontalForce(3), cmd.horizontalForce(4));
            testCase.verifyEqual(sum(cmd.extensionForce(1:2)), cmd.pairCommand(1), AbsTol=1e-10);
            testCase.verifyEqual(sum(cmd.extensionForce(3:4)), cmd.pairCommand(2), AbsTol=1e-10);
            testCase.verifyEqual(sum(cmd.horizontalForce(1:2)), cmd.pairCommand(3), AbsTol=1e-10);
            testCase.verifyEqual(sum(cmd.horizontalForce(3:4)), cmd.pairCommand(4), AbsTol=1e-10);
        end

        function testLandingAirbornePairDeployment(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.contact = [true; true; false; false];
            est.pairContact = [true; false];
            est.anyContact = true;
            est.allContacts = false;
            est.bothContactPairs = false;
            est.stepHeight = 0.4;
            est.legLen = [0.32; 0.32; 0.24; 0.22];
            est.legLenRate = zeros(4, 1);
            ctrl = initFrameController4Leg(cp);
            ctrl.planar.mode = cp.modeLand;
            ctrl.planar.tMode = 0.05;

            [ctrl, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);

            testCase.verifyEqual(ctrl.mode, cp.modeLand);
            testCase.verifyGreaterThan(cmd.extensionForce(3), 0.0);
            testCase.verifyGreaterThan(cmd.extensionForce(4), cmd.extensionForce(3));
            expectedRear3 = 0.5 * cp.lenKpFlight * (cp.landAirExtendLen - est.legLen(3));
            expectedRear4 = 0.5 * cp.lenKpFlight * (cp.landAirExtendLen - est.legLen(4));
            testCase.verifyEqual(cmd.extensionForce(3), expectedRear3, AbsTol=1e-12);
            testCase.verifyEqual(cmd.extensionForce(4), expectedRear4, AbsTol=1e-12);
        end

        function testYawRestorativeWheelSplit(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.yaw = 0.10;
            ctrl = initFrameController4Leg(cp);
            [~, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);

            testCase.verifyGreaterThan(cmd.wheelForce(1), cmd.wheelForce(2));
            testCase.verifyGreaterThan(cmd.wheelForce(3), cmd.wheelForce(4));
            testCase.verifyEqual(sum(cmd.wheelForce(1:2)), cmd.pairCommand(5), AbsTol=1e-12);
            testCase.verifyEqual(sum(cmd.wheelForce(3:4)), cmd.pairCommand(6), AbsTol=1e-12);
        end

        function testHipRollWidthTorque(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.jointPosition(:, 1) = 0.05;
            est.jointVelocity(:, 1) = 0.02;
            ctrl = initFrameController4Leg(cp);
            [~, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp);

            testCase.verifyTrue(all(cmd.hipRollWidthTorque < 0));
            testCase.verifyTrue(all(isfinite(cmd.hipRollTorqueCmd)));
        end

        function testFourLegModeTransitions(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            ctrl = initFrameController4Leg(cp);
            dt = 0.001;

            est.stepKnown = true;
            est.stepDist = cp.triggerDist - 0.1;
            est.vx = 1.0;
            [ctrl, ~] = updateFrameController4Leg(ctrl, est, dt, pf, cp);
            testCase.verifyEqual(ctrl.mode, cp.modeCrouch);

            est.meanLen = cp.zCrouch;
            est.legLen(:) = cp.zCrouch;
            [ctrl, ~] = updateFrameController4Leg(ctrl, est, dt, pf, cp);
            testCase.verifyEqual(ctrl.mode, cp.modeBoost);

            est.contact(:) = false;
            est.anyContact = false;
            est.allContacts = false;
            est.pairContact(:) = false;
            est.airTime = 0.020;
            [ctrl, ~] = updateFrameController4Leg(ctrl, est, dt, pf, cp);
            testCase.verifyEqual(ctrl.mode, cp.modeFlight);

            for k = 1:130
                est.airTime = est.airTime + dt;
                [ctrl, ~] = updateFrameController4Leg(ctrl, est, dt, pf, cp);
            end
            est.contact(1) = true;
            est.anyContact = true;
            est.pairContact(1) = true;
            [ctrl, ~] = updateFrameController4Leg(ctrl, est, dt, pf, cp);
            testCase.verifyEqual(ctrl.mode, cp.modeLand);

            est.contact(:) = true;
            est.pairContact(:) = true;
            est.allContacts = true;
            est.stepHeight = 0.4;
            est.vz = 0.0;
            est.pitch = 0.0;
            for k = 1:810
                [ctrl, ~] = updateFrameController4Leg(ctrl, est, dt, pf, cp);
            end
            testCase.verifyEqual(ctrl.mode, cp.modeFinish);
        end

        function testConversionVirtualWork3D(testCase)
            q = [0.12, 0.45, -0.35; -0.08, 0.50, -0.40; ...
                 0.06, -0.45, 0.35; -0.10, -0.50, 0.40];
            qdot = [0.02, 0.10, -0.08; -0.01, 0.06, -0.03; ...
                    0.03, -0.08, 0.05; 0.01, -0.05, 0.07];
            P = [90; 95; 100; 105];
            T = [4; 3; -2; -1];
            L = [1; -1; 0.5; -0.5];
            euler = [0.08; 0.04; 0.2];
            cmd = legCommandToJointTorque3D(P, T, L, zeros(4, 1), q, euler, 0.20, 0.03);
            leg = jointToLeg3D(q, qdot, 0.20);
            R = eulerToRotationMatrix3D(euler);
            footVelWorld = (R * leg.velocity.').';
            jointPower = sum(cmd.jointTorque .* qdot, 2);
            footPower = sum(cmd.forceWorld .* footVelWorld, 2);
            testCase.verifyEqual(jointPower, footPower, AbsTol=1e-10);
        end

        function testVectorWrapper(testCase)
            p3 = tachikoma3DParams();
            est = nominalEstimatorState3D(p3);
            estVec = slPackFrameEstimator3D(est);
            ctrlVec = slPackFrameController4Leg(initFrameController4Leg(tachikomaController4LegParams('multibody')));
            out = slController4LegVector([ctrlVec; estVec; zeros(16, 1); 0.0]);
            testCase.verifySize(out, [60, 1]);
            testCase.verifyTrue(all(isfinite(out)));
            testCase.verifyEqual(out(51), tachikomaController4LegParams('multibody').modeDrive);
        end
    end
end

function est = nominalEstimatorState3D(p)
est = initFrameEstimator3D(p);
est.calibrated = true;
est.stepKnown = false;
est.stepDist = inf;
est.stepHeight = 0.0;
est.contact(:) = true;
est.pairContact(:) = true;
est.anyContact = true;
est.allContacts = true;
est.bothContactPairs = true;
end

function estPlanar = planarEquivalentTestState(est)
estPlanar = struct();
estPlanar.calibrated = est.calibrated;
estPlanar.stepKnown = est.stepKnown;
estPlanar.stepDist = est.stepDist;
estPlanar.stepHeight = est.stepHeight;
estPlanar.vx = est.vx;
estPlanar.vz = est.vz;
estPlanar.z = est.z;
estPlanar.theta = est.pitch;
estPlanar.omega = est.pitchRate;
estPlanar.airTime = est.airTime;
estPlanar.anyContact = est.anyContact;
estPlanar.contact = [true; true];
estPlanar.bothContacts = true;
estPlanar.len = [mean(est.legLen(1:2)); mean(est.legLen(3:4))];
estPlanar.lenRate = [mean(est.legLenRate(1:2)); mean(est.legLenRate(3:4))];
estPlanar.meanLen = mean(est.legLen);
estPlanar.meanLenRate = mean(est.legLenRate);
estPlanar.relX = [mean(est.legForward(1:2)); mean(est.legForward(3:4))];
estPlanar.relVX = [mean(est.legForwardRate(1:2)); mean(est.legForwardRate(3:4))];
end
