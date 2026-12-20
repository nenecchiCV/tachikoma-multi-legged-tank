classdef tachikomaDrivingCharacteristicTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testNominalShapeMatchesSkeletonGeometry(testCase)
            shape = computeTachikomaVehicleShape();
            testCase.verifyTrue(shape.kinematicallyFeasible);
            testCase.verifyEqual(shape.wheelbase, 0.36, AbsTol=1e-12);
            testCase.verifyEqual(shape.track, 0.26, AbsTol=1e-12);
            testCase.verifyEqual(shape.bodyHeight, 0.34, AbsTol=1e-12);
            alpha = acos(0.31 / 0.40);
            expected = [0.0, alpha, -alpha; ...
                0.0, alpha, -alpha; ...
                0.0, -alpha, alpha; ...
                0.0, -alpha, alpha];
            testCase.verifyEqual(shape.jointPosition, expected, AbsTol=1e-12);
            testCase.verifyEqual(shape.totalMass, 7.94, AbsTol=1e-12);
        end

        function testNominalSkidSteerMetricsAndUnits(testCase)
            metrics = evaluateTachikomaSkidSteerShape(computeTachikomaVehicleShape());
            testCase.verifyEqual(metrics.turnResistanceMoment, 11.216, AbsTol=0.002);
            testCase.verifyEqual(metrics.availableYawMoment, 8.506, AbsTol=0.002);
            testCase.verifyEqual(metrics.steerabilityRatio, 0.758, AbsTol=0.002);
            testCase.verifyFalse(metrics.conservativeSpotTurnFeasible);
            testCase.verifyEqual(metrics.lateralAccelerationLimit, 4.089, AbsTol=0.002);
            testCase.verifyEqual(metrics.speedMetrics(4).minimumTurnRadius, 0.978, AbsTol=0.002);
        end

        function testHipRollWideningReducesSkidSteerDemand(testCase)
            narrow = evaluateTachikomaSkidSteerShape(computeTachikomaVehicleShape(0.31, 0.0, 0.0, 0.0));
            wide = evaluateTachikomaSkidSteerShape(computeTachikomaVehicleShape(0.31, 0.0, 0.0, 20.0));
            testCase.verifyEqual(wide.track, 0.26 + 2 * 0.31 * sind(20), AbsTol=1e-12);
            testCase.verifyGreaterThan(wide.steerabilityRatio, narrow.steerabilityRatio);
            testCase.verifyGreaterThan(wide.lateralAccelerationLimit, narrow.lateralAccelerationLimit);
            testCase.verifyTrue(wide.conservativeSpotTurnFeasible);
        end

        function testLowHeightNominalFrontPlacementHitsHipPitchLimit(testCase)
            shape = computeTachikomaVehicleShape(0.28, 0.0, 0.0, 0.0);
            testCase.verifyFalse(shape.kinematicallyFeasible);
            frontDiagnostics = shape.ikDiagnostics{1};
            testCase.verifyGreaterThan(frontDiagnostics.hipPitchDeg, 45.0);
            shifted = computeTachikomaVehicleShape(0.28, -0.04, 0.0, 0.0);
            testCase.verifyTrue(shifted.kinematicallyFeasible);
        end

        function testScheduleIsFeasibleAndMatchesControllerMapping(testCase)
            low = tachikomaDrivingShapeSchedule(0.0, 1.5);
            high = tachikomaDrivingShapeSchedule(2.0, 0.0);
            testCase.verifyTrue(low.shape.kinematicallyFeasible);
            testCase.verifyTrue(high.shape.kinematicallyFeasible);
            testCase.verifyLessThan(low.wheelbase, high.wheelbase);
            testCase.verifyGreaterThan(low.track, high.track);
            testCase.verifyGreaterThan(low.steerabilityRatio, high.steerabilityRatio);
            testCase.verifyEqual(low.driveFootOffsetFront, low.frontForwardOffset, AbsTol=1e-12);
            testCase.verifyEqual(low.driveFootOffsetRear, -low.rearBackwardOffset, AbsTol=1e-12);
            roll = deg2rad(low.outwardRollDeg);
            testCase.verifyEqual(low.hipRollAngleRef, [roll; -roll; roll; -roll], AbsTol=1e-12);
            testCase.verifyLessThanOrEqual(low.outwardRollDeg, 24.0);
            testCase.verifyGreaterThanOrEqual(45.0 - low.outwardRollDeg, 21.0);
        end

        function testRunnerWritesEvidenceArtifacts(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            analysis = runTachikomaDrivingCharacteristicMap(fixture.Folder);
            testCase.verifyTrue(isfile(analysis.artifacts.csv));
            testCase.verifyTrue(isfile(analysis.artifacts.scheduleCsv));
            testCase.verifyTrue(isfile(analysis.artifacts.mat));
            testCase.verifyTrue(isfile(analysis.artifacts.markdown));
            testCase.verifyEqual(height(analysis.table), 384);
            testCase.verifyEqual(height(analysis.scheduleTable), 18);
            testCase.verifyGreaterThan(nnz(analysis.table.kinematicallyFeasible), 200);
        end
    end
end
