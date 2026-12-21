classdef walkingPlannerTest < matlab.unittest.TestCase
    %WALKINGPLANNERTEST Unit tests of the walking gait/foothold/CoM planner.
    %   Covers issue #50 acceptance: phase-based gait scheduling with crawl
    %   and trot as one parameterized family, foothold selection kinematic
    %   feasibility, quasi-static crawl margins positive on flat and rough
    %   terrain, and operation both with and without the height map.

    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testCrawlScheduleSingleSwing(testCase)
            gait = tachikomaGaitParams('crawl');
            sched = initGaitScheduler(gait);
            sawSwing = false;
            for k = 1:200
                [sched, out] = updateGaitScheduler(sched, 0.01, true); %#ok<ASGLU>
                testCase.verifyLessThanOrEqual(nnz(~out.scheduledContact), 1, ...
                    'crawl must never swing more than one leg at a time');
                sawSwing = sawSwing || any(~out.scheduledContact);
                testCase.verifyGreaterThanOrEqual(nnz(out.scheduledContact), 3);
            end
            testCase.verifyTrue(sawSwing);
        end

        function testCrawlSwingSequence(testCase)
            gait = tachikomaGaitParams('crawl');
            sched = initGaitScheduler(gait);
            order = zeros(0, 1);
            for k = 1:400
                [sched, out] = updateGaitScheduler(sched, 0.005, true);
                started = find(out.events.swingStart);
                if ~isempty(started) && (isempty(order) || order(end) ~= started)
                    order(end+1, 1) = started; %#ok<AGROW>
                end
                if numel(order) >= 4
                    break;
                end
            end
            testCase.verifyEqual(order(1:4), [3; 1; 4; 2], ...
                'lateral sequence must be RL -> FL -> RR -> FR');
        end

        function testTrotDiagonalPairs(testCase)
            gait = tachikomaGaitParams('trot');
            sched = initGaitScheduler(gait);
            pairSeen = false(2, 1);
            for k = 1:200
                [sched, out] = updateGaitScheduler(sched, 0.005, true);
                swinging = find(~out.scheduledContact);
                if numel(swinging) == 2
                    if all(swinging == [1; 4]) || all(swinging == [4; 1])
                        pairSeen(1) = true;
                    elseif all(swinging == [2; 3]) || all(swinging == [3; 2])
                        pairSeen(2) = true;
                    else
                        testCase.verifyFail('trot must swing diagonal pairs only');
                    end
                end
            end
            testCase.verifyTrue(all(pairSeen), 'both diagonal pairs must appear');
        end

        function testGaitBlendContactContinuity(testCase)
            sched = initGaitScheduler(tachikomaGaitParams('crawl'));
            for k = 1:50
                [sched, ~] = updateGaitScheduler(sched, 0.02, true);
            end
            sched = startGaitBlend(sched, tachikomaGaitParams('trot'), 1.0);
            minContacts = 4;
            for k = 1:100
                [sched, out] = updateGaitScheduler(sched, 0.02, true);
                minContacts = min(minContacts, nnz(out.scheduledContact));
            end
            testCase.verifyGreaterThanOrEqual(minContacts, 2, ...
                'blend into trot must never drop below diagonal-pair support');
            testCase.verifyEqual(out.gait.name, "trot");
        end

        function testSupportPolygonTargetGeometry(testCase)
            tri = [0.0, 0.0; 0.6, 0.0; 0.0, 0.4];
            [center, margin] = supportPolygonTarget(tri, 0.0);
            testCase.verifyGreaterThan(margin, 0.0);
            testCase.verifyTrue(all(center > 0.0), 'incenter must be interior');
            % Right-triangle inradius (legs 0.6/0.4): (a + b - hypot) / 2.
            expectedInradius = (0.6 + 0.4 - hypot(0.6, 0.4)) / 2;
            testCase.verifyEqual(margin, expectedInradius, 'AbsTol', 1e-9, ...
                'the Chebyshev center of a triangle is its incenter');
        end

        function testProjectIntoShrunkPolygon(testCase)
            tri = [0.0, 0.0; 0.6, 0.0; 0.0, 0.4];
            inside = [0.1, 0.05];
            [projected, clearance] = projectIntoShrunkPolygon(inside, tri, 0.02);
            testCase.verifyEqual(projected, inside, 'AbsTol', 1e-12, ...
                'a point inside the shrunk polygon must not move');
            testCase.verifyGreaterThan(clearance, 0.0);
            outside = [0.5, 0.35];
            [projectedOut, clearanceOut] = projectIntoShrunkPolygon(outside, tri, 0.02);
            testCase.verifyGreaterThanOrEqual(clearanceOut, 0.02 - 1e-9);
            testCase.verifyLessThan(norm(projectedOut - outside), norm(outside));
        end

        function testFootholdSelectionReachable(testCase)
            gait = tachikomaGaitParams('crawl');
            skeleton = tachikomaSkeletonParams();
            context = struct();
            context.gait = gait;
            context.bodyVelocityXY = [0.08, 0.0];
            context.velocityCommand = [0.08; 0.0; 0.0];
            context.footholdsXY = [0.18, 0.13; 0.18, -0.13; -0.18, 0.13; -0.18, -0.13];
            context.footholdActive = [false; true; true; true];
            context.terrainFeatures = [];
            context.timeToTouchdown = 0.1;
            context.bodyHeight = 0.34;
            selection = selectTachikomaFoothold(1, context, skeleton=skeleton);
            testCase.verifyTrue(selection.diagnostics.reachable, ...
                'nominal foothold must be kinematically reachable on flat ground');
            testCase.verifyGreaterThan(selection.xy(1), 0.18, ...
                'Raibert placement must lead the hip in the walking direction');
        end

        function testCrawlMarginsPositiveFlat(testCase)
            [planLog, ~] = simulateWalkingPlanReplay(velocityCommand=[0.10; 0.0; 0.0], duration=8.0);
            testCase.verifyGreaterThan(planLog.metrics.minSwingMargin, 0.0, ...
                'crawl quasi-static margin must stay positive on flat ground');
            testCase.verifyEqual(planLog.metrics.negativeSwingMarginCount, 0);
            testCase.verifyGreaterThan(planLog.metrics.stepCount, 8);
        end

        function testCrawlMarginsPositiveAcrossCommands(testCase)
            commands = {[0.05; 0.0; 0.0], [0.10; 0.05; 0.0], [0.05; 0.0; deg2rad(10)]};
            for c = 1:numel(commands)
                [planLog, ~] = simulateWalkingPlanReplay(velocityCommand=commands{c}, duration=8.0);
                testCase.verifyGreaterThan(planLog.metrics.minSwingMargin, 0.0, ...
                    sprintf('margin must stay positive for command case %d', c));
            end
        end

        function testCrawlMarginsPositiveHeightfield(testCase)
            terrain = generateTachikomaTerrain(struct( ...
                'noiseAmplitude', 0.038, 'noiseSeed', 3));
            [planLog, ~] = simulateWalkingPlanReplay(velocityCommand=[0.08; 0.0; 0.0], ...
                duration=8.0, terrain=terrain, useHeightMap=true);
            testCase.verifyGreaterThan(planLog.metrics.minSwingMargin, 0.0, ...
                'margin must stay positive on the GA3 heightfield');
            testCase.verifyLessThanOrEqual(planLog.metrics.meanFootholdHeightError, 0.02, ...
                'foothold heights must track the measured surface');
        end

        function testCrawlMarginsPositiveBlocks(testCase)
            terrain = generateTachikomaTerrain(struct( ...
                'blockHeight', 0.069, 'blockDensity', 0.35, 'blockSeed', 5, ...
                'noiseAmplitude', 0.01));
            [planLog, ~] = simulateWalkingPlanReplay(velocityCommand=[0.08; 0.0; 0.0], ...
                duration=8.0, terrain=terrain, useHeightMap=true);
            testCase.verifyGreaterThan(planLog.metrics.minSwingMargin, 0.0, ...
                'margin must stay positive on the GA3 block terrain');
        end

        function testCrawlWithoutHeightMap(testCase)
            terrain = generateTachikomaTerrain(struct( ...
                'noiseAmplitude', 0.038, 'noiseSeed', 3));
            [planLog, ~] = simulateWalkingPlanReplay(velocityCommand=[0.08; 0.0; 0.0], ...
                duration=8.0, terrain=terrain, useHeightMap=false);
            testCase.verifyGreaterThan(planLog.metrics.minSwingMargin, 0.0, ...
                'planner must also operate without any height map (flat assumption)');
            testCase.verifyGreaterThan(planLog.metrics.stepCount, 8);
        end

        function testTrotTracksCommand(testCase)
            [planLog, ~] = simulateWalkingPlanReplay(velocityCommand=[0.25; 0.0; 0.0], ...
                duration=4.0, gaitName="trot");
            testCase.verifyEqual(planLog.metrics.averageForwardSpeed, 0.25, 'RelTol', 0.05, ...
                'trot reference must track the commanded speed');
            testCase.verifyGreaterThan(planLog.metrics.stepCount, 8);
        end

        function testPlannerRateCapability(testCase)
            planner = initWalkingPlanner();
            input = struct('velocityCommand', [0.1; 0; 0], 'walking', true, 'terrainFeatures', []);
            tic;
            for k = 1:100
                [planner, ~] = updateWalkingPlanner(planner, input, 0.01); %#ok<ASGLU>
            end
            elapsed = toc;
            testCase.verifyLessThan(elapsed / 100, 1 / 100, ...
                'one planning tick must run faster than the 100 Hz budget');
        end
    end
end
