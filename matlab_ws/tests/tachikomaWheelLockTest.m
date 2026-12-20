classdef tachikomaWheelLockTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testWheelForceLimitsComeFromContinuousTorque(testCase)
            lock = tachikomaWheelLockParams();
            testCase.verifyEqual(lock.rollingContinuousForce, 20.0, AbsTol=1e-12);
            testCase.verifyEqual(lock.rollingPeakForce, 50.0, AbsTol=1e-12);
            testCase.verifyGreaterThan(lock.rollingContinuousForceWithFriction, ...
                lock.rollingContinuousForce);
            testCase.verifyEqual(lock.actuator.continuousTorque, 0.60, AbsTol=1e-12);
        end

        function testPositionHoldDriftAndThermalMargin(testCase)
            evaluation = evaluateTachikomaWheelLockFeasibility();
            testCase.verifyTrue(evaluation.passed);
            testCase.verifyFalse(evaluation.brakeRequiredForPoweredHold);
            concentrated = evaluation.cases(2);
            testCase.verifyLessThan(concentrated.maxAbsDrift, 0.012);
            testCase.verifyLessThan(concentrated.torqueDemand, 0.60);
            testCase.verifyLessThan(concentrated.steadyCopperPowerEstimate, 2.0);
            boundary = evaluation.cases(3);
            testCase.verifyEqual(boundary.rollingForce, 20.0, AbsTol=1e-12);
            testCase.verifyLessThan(boundary.maxAbsDrift, 0.016);
            testCase.verifyTrue(all([evaluation.posture.continuousPass]));
        end

        function testContactQpContainsRollingForceLimit(testCase)
            problem = generateTachikomaContactForceQp(1, 1);
            testCase.verifyEqual(problem.maxRollingForce, 20.0, AbsTol=1e-12);
            testCase.verifyEqual(size(problem.A, 1), 32);
            [x, exitflag] = tachikomaActiveSetQP(problem.H, problem.f, ...
                problem.A, problem.b, problem.Aeq, problem.beq, problem.iA0);
            testCase.verifyGreaterThan(exitflag, 0);
            testCase.verifyLessThanOrEqual(max(abs(x(1:3:end))), ...
                problem.maxRollingForce + 1e-9);
            testCase.verifyLessThan(max(problem.A * x - problem.b), 1e-8);
        end

        function testTruthPackingExposesNormalAndTangentForces(testCase)
            v = zeros(181, 1);
            v(1:9) = reshape(eye(3), [], 1);
            base = 22;
            v(base + 13:base + 15) = [0.0; 20.0; 0.0];
            v(base + 16:base + 18) = [5.0; 6.0; 7.0];
            v(base + 19:base + 21) = [1.0; 2.0; 3.0];
            v(base + 22:base + 24) = [4.0; 5.0; 6.0];
            z = slPack3DTruthVector(v);
            normal = z(38:41);
            tangent = reshape(z(42:53), 4, 3);
            wall = reshape(z(54:65), 4, 3);
            testCase.verifyEqual(normal(1), 26.0, AbsTol=1e-12);
            testCase.verifyEqual(tangent(1, :), [5.0, -9.0, 7.0], AbsTol=1e-12);
            testCase.verifyEqual(wall(1, :), [5.0, -7.0, 6.0], AbsTol=1e-12);
        end

        function testContactTruthSignalSeparationAudit(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            report = audit_3d_signal_separation(rootDir);
            testCase.verifyTrue(report.passed, strjoin(report.violations, ', '));
            testCase.verifyTrue(any(contains(report.auditTargets, ...
                "foot contact-force truth isolation")));
        end

        function testRunnerWritesEvidenceArtifacts(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            evaluation = runTachikomaWheelLockEvaluation(fixture.Folder);
            testCase.verifyTrue(evaluation.passed);
            testCase.verifyTrue(isfile(evaluation.artifacts.csv));
            testCase.verifyTrue(isfile(evaluation.artifacts.postureCsv));
            testCase.verifyTrue(isfile(evaluation.artifacts.mat));
            testCase.verifyTrue(isfile(evaluation.artifacts.markdown));
        end
    end
end
