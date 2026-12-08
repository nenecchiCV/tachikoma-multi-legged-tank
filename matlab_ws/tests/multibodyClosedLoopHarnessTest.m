classdef multibodyClosedLoopHarnessTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','evaluation','simulink'}
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, rel{1})));
            end
        end
    end
    methods (Test)
        function testHarnessCompilesAndHoldsInitialPosture(testCase)
            modelName = 'tachikoma_multibody_closed_loop_test';
            modelPath = build_tachikoma_multibody_closed_loop(modelName);
            testCase.verifyTrue(isfile(modelPath));
            testCase.addTeardown(@() cleanupHarness(modelName, modelPath));
            load_system(modelPath);
            set_param(modelName, 'SimulationCommand', 'update');
            set_param(modelName, 'StopTime', '0.03');
            rng(1);
            simOut = sim(modelName);
            sens = simOut.yout.get(3).Values;
            raw = squeeze(sens.Data);
            testCase.verifyEqual(raw(3, end), 0.34, AbsTol=0.03);
            testCase.verifyLessThan(abs(raw(5, end)), 0.03);

            audit = audit_multibody_signal_separation(fileparts(fileparts(mfilename('fullpath'))), modelName);
            testCase.verifyTrue(audit.passed, strjoin(audit.violations, ', '));
        end
    end
end

function cleanupHarness(name, modelPath)
if bdIsLoaded(name)
    close_system(name, 0);
end
if isfile(modelPath)
    delete(modelPath);
end
end
