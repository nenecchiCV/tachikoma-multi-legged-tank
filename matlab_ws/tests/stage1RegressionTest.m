classdef stage1RegressionTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end
    methods (Test)
        function testBusDefinitionsLoad(testCase)
            buses = defineTachikomaBuses();
            names = fieldnames(buses);
            testCase.verifyGreaterThanOrEqual(numel(names), 5);
            for k = 1:numel(names)
                testCase.verifyClass(buses.(names{k}), 'Simulink.Bus');
                testCase.verifyNotEmpty(buses.(names{k}).Elements);
            end
        end
        function testSignalSeparationAudit(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            report = audit_signal_separation(rootDir);
            testCase.verifyTrue(report.passed, strjoin(report.violations, newline));
        end
        function testScriptSimulinkRegression(testCase)
            scriptResult = run_step_jump_scenario(1, 6.0, false, false);
            simulinkResult = run_tachikoma_frame_closed_loop(1, 6.0, false, false);
            comparison = compare_model_results({scriptResult, simulinkResult}, ...
                ["script", "simulink"], "");
            testCase.verifyLessThanOrEqual(max(comparison.deltas{strcmp(comparison.deltas.signal,'bodyPositionXZ'), 'maxAbsDelta'}), 5e-3);
            testCase.verifyTrue(comparison.passed, ...
                formattedDisplayText(comparison.checks(~comparison.checks.withinTolerance, :)));
            testCase.verifyTrue(scriptResult.evaluation.success);
            testCase.verifyTrue(simulinkResult.evaluation.success);
        end
        function testCommonEvaluationInput(testCase)
            result = run_step_jump_scenario(1, 6.0, false, false);
            common = normalize_step_jump_result(result);
            ev = evaluate_step_jump(common);
            testCase.verifyEqual(ev.success, result.evaluation.success);
            testCase.verifyEqual(ev.clearanceMargin, result.evaluation.clearanceMargin, AbsTol=1e-12);
        end
    end
end
