classdef walkingClosedLoopHarnessTest < matlab.unittest.TestCase
    %WALKINGCLOSEDLOOPHARNESSTEST Regression smoke tests for the issue #53
    %   walking closed-loop harness. The full GA1/GA2 gate verification is
    %   too long for a unit test (tens of minutes of simulation); this test
    %   pins the production scenario-vector layout, harness compilation, and
    %   a short stand-up posture hold so regressions in the integration
    %   plumbing fail fast. Authoritative gate results live in
    %   output/validation/stage3_ga1_final_matrix.csv and
    %   output/validation/stage3_ga2_final_matrix.csv.

    methods (TestClassSetup)
        function addPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','control/walking','evaluation','evaluation/walking','simulink'}
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, rel{1})));
            end
        end
    end

    methods (Test)
        function testScenarioVectorProductionDefaults(testCase)
            vec = tachikomaWalkingScenarioVector(struct());
            testCase.verifyEqual(numel(vec), 52);
            % Issue #53 final tuned configuration (see docs/plan/19).
            testCase.verifyEqual(vec(16), 1.5, AbsTol=1e-12);   % cyclePeriod
            testCase.verifyEqual(vec(17), 6.0, AbsTol=1e-12);   % plannerCorrectionGain
            testCase.verifyEqual(vec(18), 0.01, AbsTol=1e-12);  % stabilityMargin
            testCase.verifyEqual(vec(20), 3.5, AbsTol=1e-12);   % positionKdScale
            testCase.verifyEqual(vec(23), 1.5, AbsTol=1e-12);   % swingKpJointScale
            testCase.verifyEqual(vec(25), 8.0, AbsTol=1e-12);   % wheelLockKp
            testCase.verifyEqual(vec(27), 24.0, AbsTol=1e-12);  % wheelLockKi
            testCase.verifyEqual(vec(42), 5.0, AbsTol=1e-12);   % attitudeKiScale
            testCase.verifyEqual(vec(43), 1.0, AbsTol=1e-12);   % wheelLockIntegralLimit
            testCase.verifyEqual(vec(46), 0.3, AbsTol=1e-12);   % pitchShiftCoupling
        end

        function testProfileTypeMapping(testCase)
            vec = tachikomaWalkingScenarioVector(struct('walkingProfile', 'ga2_forward'));
            testCase.verifyEqual(vec(2), 4.0, AbsTol=1e-12);
            testCase.verifyEqual(vec(5), 0.10, AbsTol=1e-12);
            vec = tachikomaWalkingScenarioVector(struct('walkingProfile', 'ga2_turn'));
            testCase.verifyEqual(vec(2), 6.0, AbsTol=1e-12);
            testCase.verifyEqual(rad2deg(vec(7)), 15.0, AbsTol=1e-9);
        end

        function testHarnessCompilesAndHoldsInitialPosture(testCase)
            modelName = 'tachikoma_walking_closed_loop_test';
            modelPath = build_tachikoma_walking_closed_loop(modelName);
            testCase.verifyTrue(isfile(modelPath));
            testCase.addTeardown(@() cleanupHarness(modelName, modelPath));
            load_system(modelPath);
            set_param(modelName, 'SimulationCommand', 'update');
            simIn = tachikomaWalkingSimulationInput(1, 3.0, struct('walkingProfile', 'stand'), modelName);
            simOut = sim(simIn);
            r = tachikomaWalkingResultFromSimOut(simOut, 1, struct('walkingProfile', 'stand'));
            testCase.verifyEqual(r.truthHeight(end), 0.34, AbsTol=0.03);
            testCase.verifyLessThan(abs(r.truthRoll(end)), 0.03);
            testCase.verifyLessThan(abs(r.truthPitch(end)), 0.03);
        end

        function testGAEvaluatorsRunOnSmokeResult(testCase)
            modelName = 'tachikoma_walking_closed_loop_test_eval';
            modelPath = build_tachikoma_walking_closed_loop(modelName);
            testCase.verifyTrue(isfile(modelPath));
            testCase.addTeardown(@() cleanupHarness(modelName, modelPath));
            load_system(modelPath);
            set_param(modelName, 'SimulationCommand', 'update');
            scen = struct('walkingProfile', 'ga2_forward', 'commandDuration', 1.0);
            simIn = tachikomaWalkingSimulationInput(1, 5.5, scen, modelName);
            simOut = sim(simIn);
            r = tachikomaWalkingResultFromSimOut(simOut, 1, scen);
            met = evaluateWalkingGA2(r, scen);
            testCase.verifyTrue(isstruct(met));
            testCase.verifyTrue(isfield(met, 'pass'));
            testCase.verifyTrue(isfield(met, 'marginMin'));
            testCase.verifyTrue(isfield(met, 'velocityError'));
            testCase.verifyGreaterThan(met.marginMean, 0.0);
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
