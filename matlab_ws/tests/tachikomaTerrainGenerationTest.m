classdef tachikomaTerrainGenerationTest < matlab.unittest.TestCase

    methods (TestClassSetup)
        function addTerrainPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            for rel = {'plant/terrain', 'plant/multibody'}
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                    fullfile(rootDir, rel{1})));
            end
        end
    end

    methods (Test)
        function testSameSeedReproducesTerrain(testCase)
            options = struct('noiseAmplitude', 0.035, 'noiseSeed', 7, ...
                'blockHeight', 0.10, 'blockDensity', 2.0, 'blockSeed', 12);
            terrainA = generateTachikomaTerrain(options);
            terrainB = generateTachikomaTerrain(options);
            testCase.verifyEqual(terrainA.heightMap.z, terrainB.heightMap.z);
            testCase.verifyEqual({terrainA.blocks.center}, {terrainB.blocks.center});
            testCase.verifyNotEmpty(terrainA.blocks);
        end

        function testDifferentNoiseSeedChangesHeightfield(testCase)
            terrainA = generateTachikomaTerrain(struct('noiseAmplitude', 0.04, 'noiseSeed', 1));
            terrainB = generateTachikomaTerrain(struct('noiseAmplitude', 0.04, 'noiseSeed', 2));
            testCase.verifyGreaterThan(max(abs(terrainA.heightMap.z(:) - terrainB.heightMap.z(:))), 1e-3);
        end

        function testNoiseAmplitudeAndBandlimitedSmoothness(testCase)
            terrain = generateTachikomaTerrain(struct('noiseAmplitude', 0.04, ...
                'noiseWavelength', 0.35, 'noiseSeed', 4, 'gridResolution', 0.02));
            base = terrain.heightMap.baseWithoutBlocks;
            testCase.verifyEqual(max(abs(base(:))), 0.04, AbsTol=1e-12);
            [dzdx, dzdy] = gradient(base, terrain.heightMap.resolution);
            spatialFrequencyUpperBound = 1.0 / (0.75 * 0.35);
            gradientUpperBound = 0.04 * 2 * pi * spatialFrequencyUpperBound * 12;
            testCase.verifyLessThan(max(hypot(dzdx(:), dzdy(:))), gradientUpperBound);
        end

        function testExactBlockTruthAndSimscapeShapes(testCase)
            terrain = generateTachikomaTerrain(struct('noiseAmplitude', 0.0, ...
                'blockHeight', 0.11, 'blockSize', [0.12, 0.12], ...
                'blockDensity', 5.0, 'blockSeed', 3, 'blockAreaX', [0.4, 0.8], ...
                'blockAreaY', [-0.3, 0.3]));
            testCase.assertNotEmpty(terrain.blocks);
            block = terrain.blocks(1);
            zInside = sampleTachikomaTerrainHeight(terrain, block.center(1), block.center(2));
            zOutside = sampleTachikomaTerrainHeight(terrain, block.center(1) + 0.5, block.center(2) + 0.5);
            testCase.verifyEqual(zInside, block.top, AbsTol=1e-12);
            testCase.verifyLessThan(zOutside, block.top);
            testCase.verifyEqual(numel(terrain.simscape.bricks), numel(terrain.blocks));
            testCase.verifyEqual(terrain.simscape.bricks(1).dimensions(3), ...
                terrain.blocks(1).top - terrain.blocks(1).bottom, AbsTol=1e-12);
            testCase.verifyTrue(all([terrain.simscape.bricks.dimensions] > 0));
        end

        function testLegacyTerrainGeometryCarriesRoughContactData(testCase)
            rough = generateTachikomaTerrain(struct('noiseAmplitude', 0.02, ...
                'noiseSeed', 2, 'blockHeight', 0.09, 'blockDensity', 3.0, ...
                'blockAreaX', [0.4, 0.8], 'blockAreaY', [-0.4, 0.4]));
            terrain = tachikomaTerrainGeometry(3.0, 0.4, 0.0, rough);
            testCase.verifyEqual(terrain.roughTerrain.heightMap.z, rough.heightMap.z);
            testCase.verifyEqual(size(terrain.roughGridSurfaceSim.heightUp), size(rough.heightMap.z));
            testCase.verifyTrue(issorted(terrain.roughGridSurfaceSim.zRightVector));
            testCase.verifyEqual(numel(terrain.roughBricksSim), numel(rough.blocks));
            if ~isempty(rough.blocks)
                first = rough.blocks(1);
                converted = terrain.roughBricksSim(1);
                testCase.verifyEqual(converted.center(1), first.center(1), AbsTol=1e-12);
                testCase.verifyEqual(converted.center(3), -first.center(2), AbsTol=1e-12);
            end
        end
    end
end
