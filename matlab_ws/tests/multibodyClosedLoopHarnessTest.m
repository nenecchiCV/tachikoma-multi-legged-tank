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
        function testStage3ProductionParameterSet(testCase)
            cp = tachikomaControllerParams('multibody');
            testCase.verifyEqual(cp.triggerDist, 0.50, AbsTol=1e-12);
            testCase.verifyEqual(cp.boostLenSyncKp, 1000.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.boostLenSyncKd, 200.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.boostFrontSwingOmegaK, -96.25, AbsTol=1e-12);
            testCase.verifyEqual(cp.boostRearSwingOmegaK, 110.55, AbsTol=1e-12);
            testCase.verifyEqual(cp.flightFootForwardRear, 0.20, AbsTol=1e-12);
            testCase.verifyEqual(cp.singleFrontKp, 2.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.singleFrontKd, 0.5, AbsTol=1e-12);
            testCase.verifyEqual(cp.singleRearKp, 4.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.vLand, 0.0, AbsTol=1e-12);
        end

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
