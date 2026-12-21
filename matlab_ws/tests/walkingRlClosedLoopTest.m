classdef walkingRlClosedLoopTest < matlab.unittest.TestCase
    %WALKINGRLCLOSEDLOOPTEST Regression of the RL standing MIL harness (#52).
    %   Verifies that the exported Isaac MLP policy integrated in the
    %   Simscape MIL keeps the robot standing through the walking estimation
    %   layer, that no ESTOP is declared, and that the same seed reproduces
    %   the same response — the regression contract of the sim-to-sim gate.

    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testStandingHarnessKeepsPosture(testCase)
            [result, ~] = run_tachikoma_rl_standing(1, 1.0, struct());
            testCase.verifyFalse(result.metrics.fell, 'robot must not fall');
            testCase.verifyFalse(result.metrics.estopTriggered, 'no ESTOP in nominal standing');
            testCase.verifyGreaterThan(result.metrics.heightEnd, 0.25, ...
                'height must stay in the standing range');
            testCase.verifyLessThan(result.metrics.maxAbsRollDeg, 10.0, 'roll bounded');
            testCase.verifyLessThan(result.metrics.maxAbsPitchDeg, 10.0, 'pitch bounded');
        end

        function testSameSeedReproducibility(testCase)
            [resultA, ~] = run_tachikoma_rl_standing(7, 0.5, struct());
            [resultB, ~] = run_tachikoma_rl_standing(7, 0.5, struct());
            testCase.verifyEqual(resultA.truth.bodyPosition, resultB.truth.bodyPosition, ...
                'same seed must reproduce the same truth trajectory');
            testCase.verifyEqual(resultA.trace.jointPosition, resultB.trace.jointPosition, ...
                'same seed must reproduce the same joint trajectory');
        end

        function testObservationPipelineOnlyUsesEstimatorInterface(testCase)
            % The audit covers the wrappers, the estimator chain, and the
            % sens/z fanout of the harness model.
            report = audit_rl_signal_separation();
            testCase.verifyTrue(report.pass, strjoin(report.violations, newline));
        end

        function testAuditDetectsTruthLeak(testCase)
            % Wiring truth z to an extra block must fail the audit.
            modelName = 'tachikoma_rl_closed_loop';
            load_system(modelName);
            testCase.addTeardown(@() close_system(modelName, 0));
            add_block('simulink/Sinks/Terminator', [modelName '/truth leak']);
            add_line(modelName, '3d multibody plant/2', 'truth leak/1');
            report = audit_rl_signal_separation();
            testCase.verifyFalse(report.pass, 'a truth z leak must be detected');
        end
    end
end
