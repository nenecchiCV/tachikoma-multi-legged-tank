classdef legConversionTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testVirtualWorkPrinciple(testCase)
            q = [0.55, -0.72; 0.25, -0.40; -0.10, 0.30];
            qdot = [0.20, -0.15; -0.30, 0.25; 0.10, 0.05];
            P = [120; 80; 40];
            T = [10; -15; 5];
            cmd = legCommandToJointTorque(P, T, zeros(3, 1), q, 0.20, 0.03, 1);
            leg = jointToEquivalentLeg(q, qdot, 0.20);

            jointWork = sum(cmd.jointTorque .* qdot, 2);
            footWork = sum(cmd.forcePerLeg .* leg.footVelocityBody, 2);
            testCase.verifyEqual(jointWork, footWork, AbsTol=1e-11);
        end

        function testWorldFrameVirtualWork(testCase)
            q = [0.55, -0.72; -0.30, 0.45; 0.10, -0.10];
            qdot = [0.20, -0.15; -0.10, 0.25; 0.05, -0.05];
            P = [120; 80; 40];
            T = [10; -15; 5];
            for theta = [-0.3, 0.3]
                cmd = legCommandToJointTorque(P, T, zeros(3, 1), q, 0.20, 0.03, 1, theta, "world");
                leg = jointToEquivalentLeg(q, qdot, 0.20);
                ct = cos(theta);
                st = sin(theta);
                R = [ct, -st; st, ct];
                footVelWorld = (R * leg.footVelocityBody.').';
                jointWork = sum(cmd.jointTorque .* qdot, 2);
                footWork = sum(cmd.forcePerLeg .* footVelWorld, 2);
                testCase.verifyEqual(jointWork, footWork, AbsTol=1e-9);
            end
        end

        function testWorldFrameRotationDirection(testCase)
            q = [0.55, -0.55];
            % Pure world vertical force at nonzero pitch produces a horizontal
            % body-frame component that a body-frame conversion would miss.
            cmdW = legCommandToJointTorque(100, 0, 0, q, 0.20, 0.03, 1, 0.3, "world");
            cmdB = legCommandToJointTorque(100, 0, 0, q, 0.20, 0.03, 1);
            testCase.verifyTrue(max(abs(cmdW.jointTorque - cmdB.jointTorque), [], 'all') > 1e-9);
            cmd0 = legCommandToJointTorque(100, 0, 0, q, 0.20, 0.03, 1, 0.0, "world");
            testCase.verifyEqual(cmd0.jointTorque, cmdB.jointTorque, AbsTol=1e-12);
        end

        function testRoundTripOverWorkspace(testCase)
            r = [0.23; 0.31; 0.38; 0.399];
            phi = [-0.20; 0.0; 0.15; 0.25];
            inv = equivalentLegToJointAngles(r, phi, 0.20);
            leg = jointToEquivalentLeg(inv.jointPosition, [], 0.20);

            testCase.verifyEqual(leg.length, r, AbsTol=1e-12);
            testCase.verifyEqual(leg.angle, phi, AbsTol=1e-12);
            testCase.verifyFalse(any(inv.clipped));
        end

        function testSingularPostureRemainsFinite(testCase)
            q = [0.0, 0.0; 1e-8, -1e-8];
            qdot = [0.2, -0.2; 0.2, -0.2];
            leg = jointToEquivalentLeg(q, qdot, 0.20);
            cmd = legCommandToJointTorque([100; 100], [10; 10], [0; 0], q, 0.20, 0.03, 1);
            inv = equivalentLegToJointAngles(0.41, 0.0, 0.20);

            testCase.verifyTrue(all(isfinite(leg.lengthRate)));
            testCase.verifyTrue(all(isfinite(leg.angleRate)));
            testCase.verifyTrue(all(isfinite(cmd.jointTorque), 'all'));
            testCase.verifyTrue(inv.clipped);
            testCase.verifyEqual(inv.effectiveLength, 0.40, AbsTol=1e-12);
        end

        function testWheelTorqueAndPairScaling(testCase)
            q = [0.55, -0.55];
            cmd = legCommandToJointTorque(120, 20, 8, q, 0.20, 0.03, 2);

            testCase.verifyEqual(cmd.forcePerLeg, [10, -60], AbsTol=1e-12);
            testCase.verifyEqual(cmd.wheelTorque, 0.12, AbsTol=1e-12);
            testCase.verifyEqual(cmd.groupWheelTorque, 0.24, AbsTol=1e-12);
            testCase.verifyEqual(cmd.groupJointTorque, 2 * cmd.jointTorque, AbsTol=1e-12);
        end

        function testThreeColumnEncoderInput(testCase)
            jointPosition = [zeros(4, 1), repmat([0.55, -0.55], 4, 1)];
            jointVelocity = zeros(4, 3);
            leg = jointToEquivalentLeg(jointPosition, jointVelocity, 0.20);
            cmd = legCommandToJointTorque(ones(4, 1), zeros(4, 1), zeros(4, 1), jointPosition);

            testCase.verifySize(leg.length, [4, 1]);
            testCase.verifySize(cmd.jointTorque, [4, 2]);
        end

        function testReducedForceCommandToBus(testCase)
            q = [0.55, -0.55; -0.55, 0.55];
            u = [100; 120; 10; -5; 4; 6];
            cmd = planarForceCommandToJointBus(u, q, 0.20, 0.03);

            testCase.verifySize(cmd.hipPitchTorqueCmd, [4, 1]);
            testCase.verifyEqual(cmd.hipPitchTorqueCmd(1), cmd.hipPitchTorqueCmd(2), AbsTol=1e-12);
            testCase.verifyEqual(cmd.hipPitchTorqueCmd(3), cmd.hipPitchTorqueCmd(4), AbsTol=1e-12);
            testCase.verifyEqual(cmd.hipRollTorqueCmd, zeros(4, 1), AbsTol=1e-12);
            testCase.verifyEqual(cmd.wheelTorqueCmd, [0.06; 0.06; 0.09; 0.09], AbsTol=1e-12);
        end
    end
end
