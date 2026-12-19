classdef threeDClosedLoopHarnessTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','control/mode','evaluation','simulink','simulink/multibody'}
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, rel{1})));
            end
        end
    end
    methods (Test)
        function testStage5ProductionParameterSet(testCase)
            cp = tachikomaController4LegParams('multibody');
            testCase.verifyEqual(cp.triggerDist, 0.50, AbsTol=1e-12);
            testCase.verifyEqual(cp.boostLenSyncKp, 8000.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.boostLenSyncKd, 1600.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.flightFootForwardRear, 0.26, AbsTol=1e-12);
            testCase.verifyEqual(cp.flightLandLen, 0.34, AbsTol=1e-12);
            testCase.verifyTrue(cp.useFlightProfileRate);
            testCase.verifyEqual(cp.flightSpeedTarget, 1.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.vLandFinal, 0.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.landSpeedHoldTime, 0.60, AbsTol=1e-12);
            testCase.verifyEqual(cp.landAirExtendLen, 0.34, AbsTol=1e-12);
            testCase.verifyEqual(cp.rollKp, 70.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.hipRollKp, 6.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.hipRollLateralVelocityGain, 2.0, AbsTol=1e-12);
            testCase.verifyEqual(cp.hipRollAngleRefMax, 0.20, AbsTol=1e-12);
            testCase.verifyEqual(cp.yawKp, 2.0, AbsTol=1e-12);
        end

        function testHarnessCompilesAndHoldsInitialPosture(testCase)
            modelName = 'tachikoma_3d_mb_closed_loop_test';
            modelPath = build_tachikoma_3d_mb_closed_loop(modelName);
            testCase.verifyTrue(isfile(modelPath));
            testCase.addTeardown(@() cleanupHarness(modelName, modelPath));
            load_system(modelPath);
            set_param(modelName, 'SimulationCommand', 'update');
            set_param(modelName, 'StopTime', '0.03');
            rng(1);
            simOut = sim(modelName);
            sens = simOut.yout.get(3).Values;
            raw = squeeze(sens.Data);
            % sens body position channels are simulation coordinates
            % x-forward/y-up/z-right; the nominal level height is 0.34 m.
            testCase.verifyEqual(raw(17, end), 0.34, AbsTol=0.03);
            testCase.verifyLessThan(abs(raw(18, end)), 0.02);

            audit = audit_3d_signal_separation(fileparts(fileparts(mfilename('fullpath'))), modelName);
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
