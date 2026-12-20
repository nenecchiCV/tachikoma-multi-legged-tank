classdef tachikomaHeightMapPerceptionTest < matlab.unittest.TestCase

    methods (TestClassSetup)
        function addPerceptionPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            for rel = {'plant/terrain', 'perception'}
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                    fullfile(rootDir, rel{1})));
            end
        end
    end

    methods (Test)
        function testNoiselessMapMatchesTruthInsideConfidenceInterval(testCase)
            terrain = generateTachikomaTerrain(struct('noiseAmplitude', 0.03, 'noiseSeed', 4));
            pose = struct('x', 0.2, 'y', -0.1, 'yaw', 0.2);
            [heightMap, info] = simulateTachikomaHeightMap(terrain, pose, ...
                time=0.0, radius=0.20, resolution=0.02, maxRange=0.20, ...
                rangeNoiseStd=0.0, distanceNoiseStd=0.0, attitudeDriftStd=0.0, seed=3);
            valid = heightMap.valid;
            testCase.verifyEqual(heightMap.height(valid), info.truthHeightAtCells(valid), AbsTol=1e-12);
            testCase.verifyGreaterThanOrEqual(heightMap.upper(valid), heightMap.height(valid));
            testCase.verifyLessThanOrEqual(heightMap.lower(valid), heightMap.height(valid));
            testCase.verifyFalse(all(valid(:)), 'square-grid corners should be outside circular max range');
        end

        function testNoiseAndUncertaintyStatisticsFollowSpecification(testCase)
            terrain = generateTachikomaTerrain(struct('noiseAmplitude', 0.0));
            pose = struct('x', 0.0, 'y', 0.0, 'yaw', 0.0);
            [heightMap, info] = simulateTachikomaHeightMap(terrain, pose, ...
                time=2.0, radius=0.40, resolution=0.02, maxRange=0.40, ...
                rangeNoiseStd=0.006, distanceNoiseStd=0.003, attitudeDriftStd=0.002, seed=9);
            valid = heightMap.valid;
            errorRatio = info.noise(valid) ./ heightMap.sigma(valid);
            testCase.verifyLessThan(abs(mean(errorRatio)), 0.12);
            testCase.verifyEqual(std(errorRatio), 1.0, RelTol=0.18);
            testCase.verifyTrue(all(heightMap.sigma(valid) >= 0.006));
            testCase.verifyTrue(all(heightMap.upper(valid) >= heightMap.height(valid)));
        end

        function testUpdateRateAndLatencySelectDelayedPose(testCase)
            terrain = generateTachikomaTerrain();
            poseAtTime = @(t) struct('x', t, 'y', 0.0, 'yaw', 0.0);
            heightMap = simulateTachikomaHeightMap(terrain, poseAtTime, ...
                time=1.0, latency=0.30, updateRate=10.0, radius=0.10, ...
                resolution=0.02, rangeNoiseStd=0.0, distanceNoiseStd=0.0, attitudeDriftStd=0.0);
            testCase.verifyEqual(heightMap.measurementTime, 0.7, AbsTol=1e-12);
            testCase.verifyEqual(heightMap.robotPose.x, 0.7, AbsTol=1e-12);
            testCase.verifyEqual(heightMap.sampleIndex, 7);
        end

        function testPreprocessingDepressesBlockEdgeFootability(testCase)
            terrain = generateTachikomaTerrain(struct('noiseAmplitude', 0.0, ...
                'blockHeight', 0.12, 'blockSize', [0.12, 0.12], 'blockDensity', 20.0, ...
                'blockSeed', 5, 'blockAreaX', [0.0, 0.2], 'blockAreaY', [-0.1, 0.1]));
            testCase.assertNotEmpty(terrain.blocks);
            block = terrain.blocks(1);
            pose = struct('x', block.center(1), 'y', block.center(2), 'yaw', 0.0);
            heightMap = simulateTachikomaHeightMap(terrain, pose, ...
                time=0.0, radius=0.20, resolution=0.01, maxRange=0.20, ...
                latency=0.0, rangeNoiseStd=0.0, distanceNoiseStd=0.0, attitudeDriftStd=0.0);
            features = preprocessTachikomaHeightMap(heightMap, edgeHeightThreshold=0.05);
            [~, ixEdge] = min(abs(features.xVector - (0.5 * block.size(1) + 0.005)));
            [~, iyCenter] = min(abs(features.yVector));
            [~, ixCenter] = min(abs(features.xVector));
            edgeScore = features.footability(iyCenter, ixEdge);
            centerScore = features.footability(iyCenter, ixCenter);
            testCase.verifyLessThan(edgeScore, centerScore);
            testCase.verifyTrue(any(features.edgeMask(:)));
            testCase.verifyGreaterThan(max(features.planeLabels(:)), 0);
            testCase.verifyTrue(all(features.traversability(:) >= 0));
            testCase.verifyTrue(all(features.traversability(:) <= 1));
        end

        function testVisualizationCanBeCreated(testCase)
            terrain = generateTachikomaTerrain(struct('noiseAmplitude', 0.02));
            heightMap = simulateTachikomaHeightMap(terrain, [0, 0, 0, 0, 0, 0], ...
                radius=0.10, resolution=0.02, maxRange=0.10, rangeNoiseStd=0.0, ...
                distanceNoiseStd=0.0, attitudeDriftStd=0.0, latency=0.0);
            features = preprocessTachikomaHeightMap(heightMap);
            fig = plotTachikomaTerrainProducts(heightMap, features, visible=false);
            testCase.addTeardown(@() close(fig));
            testCase.verifyClass(fig, 'matlab.ui.Figure');
            testCase.verifyEqual(char(fig.Visible), 'off');
        end
    end
end
