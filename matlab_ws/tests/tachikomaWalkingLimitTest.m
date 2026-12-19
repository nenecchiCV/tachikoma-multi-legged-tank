classdef tachikomaWalkingLimitTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testNominalFootIkAndHipPitchLimit(testCase)
            skeleton = tachikomaSkeletonParams();
            [within, ~, diag0] = tachikomaFootIkWithinLimits([0.0, 0.0, -0.31], 1.0, skeleton);
            testCase.verifyTrue(within);
            testCase.verifyEqual(diag0.radial, 0.31, AbsTol=1e-12);
            [forwardWithin, ~, diagForward] = tachikomaFootIkWithinLimits([0.06, 0.0, -0.31], 1.0, skeleton);
            testCase.verifyFalse(forwardWithin);
            testCase.verifyGreaterThan(diagForward.hipPitchDeg, skeleton.joints.hipPitch.limitDeg(2));
        end

        function testNominalReachMatchesStageOneEnvelope(testCase)
            reach = computeTachikomaWalkingReach(0.34, 0.0, 0.0, 0.06, scanStep=0.002);
            testCase.verifyEqual(reach.positiveReach, 0.136, AbsTol=0.004);
            testCase.verifyEqual(reach.negativeReach, 0.078, AbsTol=0.004);
            testCase.verifyEqual(reach.symmetricHeight, min(reach.positiveReach, reach.negativeReach), AbsTol=1e-12);
        end

        function testStaticFeasibleRegionReflectsAsymmetricHipPitchMargin(testCase)
            region = computeTachikomaStaticFeasibleRegion(0.34, 0.0, 0.0, ...
                maxOffset=0.30, offsetStep=0.01);
            testCase.verifyTrue(region.centerFeasible);
            testCase.verifyEqual(region.xPlus, 0.18, AbsTol=0.011);
            testCase.verifyEqual(region.xMinus, 0.03, AbsTol=0.011);
            testCase.verifyEqual(region.yPlus, 0.13, AbsTol=0.011);
            testCase.verifyEqual(region.yMinus, 0.13, AbsTol=0.011);
            testCase.verifyLessThan(region.centerSupport.maxAbsTorque, region.torqueLimit);
        end

        function testAdaptiveStanceRestoresLowRolledCenter(testCase)
            contacts = optimizeTachikomaStanceContacts(0.32, 5.0, 0.0);
            support = evaluateTachikomaStaticSupport(0.32, 5.0, 0.0, [0.0, 0.0], ...
                contactXY=contacts.xy);
            testCase.verifyTrue(support.feasible);
            testCase.verifyTrue(any(abs(contacts.offsetFromHipXY(:)) > 0.0));
        end

        function testTurnStepLimitDependsOnBodyHeight(testCase)
            turn34 = computeTachikomaTurnStepLimit(0.34);
            turn32 = computeTachikomaTurnStepLimit(0.32);
            testCase.verifyEqual(turn34.maxAbsDeg, 64.4, AbsTol=0.6);
            testCase.verifyLessThan(turn32.maxAbsDeg, 5.0);
            testCase.verifyEqual(turn34.recommendedGateDeg, 20.0, AbsTol=1e-12);
        end

        function testWalkingLimitArtifactTableShape(testCase)
            artifactPath = fullfile(fileparts(fileparts(mfilename('fullpath'))), '..', 'output', 'validation', 'stage1_walking_height_limits.csv');
            if ~isfile(artifactPath)
                testCase.assumeTrue(false, 'walking limit artifact has not been generated');
            end
            tableData = readtable(artifactPath);
            testCase.verifyEqual(height(tableData), 32);
            baseline = tableData(tableData.bodyHeight == 0.34 & tableData.rollDeg == 0 & ...
                tableData.pitchDeg == 0 & tableData.footLift == 0.04, :);
            testCase.verifyEqual(height(baseline), 1);
            testCase.verifyEqual(baseline.heightNoiseAmplitudeLimitM, 0.048, AbsTol=0.003);
            testCase.verifyEqual(baseline.blockHeightLimitM, 0.086, AbsTol=0.003);
            testCase.verifyTrue(logical(baseline.quasiStaticFeasible));
            testCase.verifyEqual(baseline.ga3NoiseHeightLimitM, 0.048, AbsTol=0.003);
        end
    end
end
