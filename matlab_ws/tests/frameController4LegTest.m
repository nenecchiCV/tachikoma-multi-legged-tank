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
            cp2 = tachikomaControllerParams('multibody');
            est3 = nominalEstimatorState3D(p3);
            ctrl4 = initFrameController4Leg(cp4);
            [ctrl4, cmd] = updateFrameController4Leg(ctrl4, est3, 0.001, pf, cp4); %#ok<NASGU>

            estPlanar = planarEquivalentTestState(est3);
            ctrlPlanar = initFrameController(cp2);
            [ctrlPlanar, uPlanar] = updateFrameController(ctrlPlanar, estPlanar, 0.001, pf, cp2); %#ok<NASGU>

            pairSum = [sum(cmd.extensionForce(1:2)); sum(cmd.extensionForce(3:4)); ...
                sum(cmd.horizontalForce(1:2)); sum(cmd.horizontalForce(3:4)); ...
                sum(cmd.wheelForce(1:2)); sum(cmd.wheelForce(3:4))];
            testCase.verifyEqual(cmd.pairCommand, uPlanar, AbsTol=1e-12);
            testCase.verifyEqual(pairSum, uPlanar, AbsTol=1e-12);
        end

        function testRollRestorativeDistribution(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.roll = 0.10;
            ctrl = initFrameController4Leg(cp);
            [ctrl, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp); %#ok<NASGU>

            testCase.verifyGreaterThan(cmd.extensionForce(2), cmd.extensionForce(1));
            testCase.verifyGreaterThan(cmd.extensionForce(4), cmd.extensionForce(3));
            testCase.verifyEqual(sum(cmd.extensionForce(1:2)), cmd.pairCommand(1), AbsTol=1e-12);
            testCase.verifyEqual(sum(cmd.extensionForce(3:4)), cmd.pairCommand(2), AbsTol=1e-12);
        end

        function testYawRestorativeWheelSplit(testCase)
            p3 = tachikoma3DParams();
            pf = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = nominalEstimatorState3D(p3);
            est.yaw = 0.10;
            ctrl = initFrameController4Leg(cp);
            [ctrl, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp); %#ok<NASGU>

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
            [ctrl, cmd] = updateFrameController4Leg(ctrl, est, 0.001, pf, cp); %#ok<NASGU>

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
            ctrlVec = slPackFrameController(initFrameController(tachikomaControllerParams('multibody')));
            out = slController4LegVector([ctrlVec; estVec; zeros(16, 1); 0.0]);
            testCase.verifySize(out, [52, 1]);
            testCase.verifyTrue(all(isfinite(out)));
            testCase.verifyEqual(out(50), tachikomaController4LegParams('multibody').modeDrive);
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
