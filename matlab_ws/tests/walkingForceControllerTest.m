classdef walkingForceControllerTest < matlab.unittest.TestCase
    %WALKINGFORCECONTROLLERTEST Unit tests of the walking force execution layer.
    %   Covers issue #51 acceptance: the stance force-allocation QP respects
    %   friction cone, normal-force, and wheel rolling-force constraints while
    %   tracking the body wrench; the four-leg stance bench tracks pose steps
    %   inside the GA1 tolerances; swing trajectories satisfy apex clearance
    %   and endpoint exactness; the force tick meets the 500 Hz budget.

    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testAllocationVerticalWrench(testCase)
            contacts = [0.18, 0.13, 0.0; 0.18, -0.13, 0.0; -0.18, 0.13, 0.0; -0.18, -0.13, 0.0];
            mass = 7.92;
            wrench = [0.0; 0.0; mass * 9.81; 0.0; 0.0; 0.0];
            [forces, info] = allocateWalkingStanceForces(contacts, wrench, [0.0; 0.0; 0.34], 0.0);
            testCase.verifyGreaterThan(info.exitflag, 0);
            testCase.verifyEqual(sum(forces(:, 3)), mass * 9.81, 'AbsTol', 1e-3);
            testCase.verifyTrue(all(forces(:, 3) >= -1e-9), 'normal forces must stay nonnegative');
            testCase.verifyLessThan(norm(info.wrenchError), 1e-2);
        end

        function testAllocationRollingLimit(testCase)
            contacts = [0.18, 0.13, 0.0; 0.18, -0.13, 0.0; -0.18, 0.13, 0.0; -0.18, -0.13, 0.0];
            wrench = [100.0; 0.0; 7.92 * 9.81; 0.0; 0.0; 0.0];
            [forces, ~] = allocateWalkingStanceForces(contacts, wrench, [0.0; 0.0; 0.34], 0.0, ...
                maxRollingForce=20.0);
            testCase.verifyLessThanOrEqual(max(abs(forces(:, 1))), 20.0 + 1e-6, ...
                'the continuous rolling-force limit must never be exceeded');
        end

        function testAllocationOverDemandConstraintSafety(testCase)
            contacts = [0.18, 0.13, 0.0; 0.18, -0.13, 0.0; -0.18, 0.13, 0.0; -0.18, -0.13, 0.0];
            % 800 N forward is far beyond the 4 x 20 N rolling capacity: the
            % solver may fail numerically, but even the fallback must never
            % violate the hardware-protecting constraints.
            wrench = [800.0; 200.0; 7.92 * 9.81; 0.0; 0.0; 0.0];
            warningState = warning('off', 'MATLAB:nearlySingularMatrix');
            cleanup = onCleanup(@() warning(warningState));
            [forces, ~] = allocateWalkingStanceForces(contacts, wrench, [0.0; 0.0; 0.34], 0.0, ...
                maxRollingForce=20.0);
            testCase.verifyLessThanOrEqual(max(abs(forces(:, 1))), 20.0 + 1e-6, ...
                'rolling limit must hold even when the wrench demand is infeasible');
            testCase.verifyTrue(all(forces(:, 3) >= -1e-9), 'normal forces must stay nonnegative');
            testCase.verifyLessThanOrEqual(max(forces(:, 3)), 180.0 + 1e-6);
        end

        function testAllocationFrictionCone(testCase)
            contacts = [0.18, 0.13, 0.0; 0.18, -0.13, 0.0; -0.18, 0.13, 0.0; -0.18, -0.13, 0.0];
            wrench = [0.0; 60.0; 7.92 * 9.81; 0.0; 0.0; 0.0];
            mu = 0.7;
            [forces, ~] = allocateWalkingStanceForces(contacts, wrench, [0.0; 0.0; 0.34], 0.0, mu=mu);
            ratio = abs(forces(:, 2)) ./ max(forces(:, 3), 1e-9);
            testCase.verifyLessThanOrEqual(max(ratio), mu + 1e-6, ...
                'lateral friction ratio must respect the linearized cone');
        end

        function testAllocationThreeLegStance(testCase)
            contacts = [0.18, 0.13, 0.0; 0.18, -0.13, 0.0; -0.18, -0.13, 0.0];
            wrench = [0.0; 0.0; 7.92 * 9.81; 0.0; 0.0; 0.0];
            [forces, info] = allocateWalkingStanceForces(contacts, wrench, [0.0; 0.0; 0.34], 0.0);
            testCase.verifyGreaterThan(info.exitflag, 0);
            testCase.verifyEqual(sum(forces(:, 3)), 7.92 * 9.81, 'AbsTol', 5e-2, ...
                'three-leg triangles must still carry the full weight');
        end

        function testAllocationRate500Hz(testCase)
            contacts = [0.18, 0.13, 0.0; 0.18, -0.13, 0.0; -0.18, 0.13, 0.0; -0.18, -0.13, 0.0];
            wrench = [0.0; 0.0; 7.92 * 9.81; 0.0; 0.0; 0.0];
            activeSet = [];
            tic;
            for k = 1:100
                [~, info] = allocateWalkingStanceForces(contacts, wrench, [0.0; 0.0; 0.34], ...
                    0.0, activeSetIn=activeSet);
                activeSet = info.activeSetOut;
            end
            elapsed = toc / 100;
            testCase.verifyLessThan(elapsed, 1 / 500, ...
                'warm-started allocation must fit the 500 Hz force budget');
        end

        function testBezierSwingPath(testCase)
            liftoff = [0.15; 0.13; 0.0];
            touchdown = [0.25; 0.13; 0.02];
            apexHeight = 0.04;
            [p0, ~, ~] = bezierSwingTrajectory(liftoff, touchdown, apexHeight, 0.0, 0.125);
            [p1, ~, ~] = bezierSwingTrajectory(liftoff, touchdown, apexHeight, 1.0, 0.125);
            testCase.verifyEqual(p0, liftoff, 'AbsTol', 1e-12);
            testCase.verifyEqual(p1, touchdown, 'AbsTol', 1e-12);
            apexAchieved = -Inf;
            monotone = true;
            previousX = -Inf;
            for s = 0:0.01:1
                [p, ~, ~] = bezierSwingTrajectory(liftoff, touchdown, apexHeight, s, 0.125);
                apexAchieved = max(apexAchieved, p(3) - max(liftoff(3), touchdown(3)));
                if p(1) < previousX - 1e-12
                    monotone = false;
                end
                previousX = p(1);
            end
            testCase.verifyGreaterThanOrEqual(apexAchieved, apexHeight - 5e-3, ...
                'swing apex must clear the foothold height plus the step margin');
            testCase.verifyTrue(monotone, 'horizontal progress must be monotone');
        end

        function testSwingBenchNominalTouchdown(testCase)
            % The swing command chain must land the foot on the planned
            % foothold within the single-bench tolerance.
            [~, summary] = simulateWalkingSwingBench('scenario', 'nominal');
            testCase.verifyLessThan(summary.touchdownErrorNorm, 0.005, ...
                'nominal swing touchdown error must stay below 5 mm');
            testCase.verifyTrue(summary.swingEndedInStance, 'swing leg must commit to stance');
        end

        function testSwingBenchEarlyContact(testCase)
            % Early touchdown must abort the swing and join the stance set.
            [benchLog, summary] = simulateWalkingSwingBench('scenario', 'earlyContact'); %#ok<ASGLU>
            testCase.verifyTrue(summary.swingEndedInStance, 'early-contacted leg must end in stance');
            idx70 = find(benchLog.swingProgress >= 0.7, 1);
            shortlyAfter = min(idx70 + 10, size(benchLog.effectiveStance, 1));
            testCase.verifyTrue(benchLog.effectiveStance(shortlyAfter, 1), ...
                'the leg must be in the stance allocation within a few ticks of early contact');
        end

        function testSwingBenchLateContactProbe(testCase)
            % Late contact must probe below the planned surface until the
            % foot finds the ground, then commit to stance.
            [~, summary] = simulateWalkingSwingBench('scenario', 'lateContact');
            testCase.verifyGreaterThan(summary.maxProbeDepth, 0.010, ...
                'the probe must descend at least 10 mm for a missing foothold');
            testCase.verifyTrue(summary.swingEndedInStance, 'probing leg must eventually commit');
            testCase.verifyLessThan(abs(summary.touchdownErrorXYZ(3) + summary.maxProbeDepth), 0.002, ...
                'the foot must stop within 2 mm of the probed ground depth');
        end

        function testStanceBenchHeightHold(testCase)
            [benchLog, finalState] = simulateWalkingStanceBench(duration=2.0, ...
                poseStep=struct('height', 0.34, 'roll', 0.0, 'pitch', 0.0));
            testCase.verifyLessThan(abs(finalState.position(3) - 0.34), 0.005);
            testCase.verifyGreaterThan(min(benchLog.minNormalForce), 0.0, ...
                'feet must never pull on the ground');
        end

        function testStanceBenchPoseStep(testCase)
            step = struct('height', 0.36, 'roll', deg2rad(3.0), 'pitch', deg2rad(-2.0));
            [benchLog, finalState] = simulateWalkingStanceBench(duration=4.0, poseStep=step);
            testCase.verifyLessThan(abs(finalState.position(3) - 0.36), 0.01, ...
                'GA1 height steady-state error limit is 0.01 m');
            testCase.verifyLessThan(abs(rad2deg(finalState.euler(1)) - 3.0), 1.0, ...
                'GA1 roll steady-state error limit is 1 deg');
            testCase.verifyLessThan(abs(rad2deg(finalState.euler(2)) + 2.0), 1.0, ...
                'GA1 pitch steady-state error limit is 1 deg');
            postStep = benchLog.time >= 0.5;
            heightOvershoot = max(benchLog.position(postStep, 3)) - 0.36;
            testCase.verifyLessThan(heightOvershoot, 0.01, ...
                'height overshoot must stay small');
            testCase.verifyLessThanOrEqual(max(benchLog.maxRollingForce), 20.0 + 1e-6, ...
                'rolling-force limit must hold through the transient');
            testCase.verifyGreaterThan(min(benchLog.minNormalForce), 0.0);
        end

        function testControllerOutputFormat(testCase)
            planner = initWalkingPlanner();
            ctrl = initWalkingForceController();
            skeleton = ctrl.skeleton;
            g = skeleton.geometry;
            input = struct('velocityCommand', [0.05; 0.0; 0.0], 'walking', true, 'terrainFeatures', []);
            [planner, out] = updateWalkingPlanner(planner, input, 0.02); %#ok<ASGLU>
            elbowSigns = [1.0; 1.0; -1.0; -1.0];
            rotB = eye(3);
            jp = zeros(4, 3);
            for leg = 1:4
                hipW = [out.bodyRefXY; out.bodyRefZ] + [g.hipPositions(leg, 1:2), 0.0].';
                footC = out.contactsWorld(leg, :).' + [0.0; 0.0; g.wheelRadius];
                fh = rotB.' * (footC - hipW);
                jp(leg, :) = legInverseKinematics3D(fh.', g.thighLength, elbowSigns(leg));
            end
            state = struct('position', [out.bodyRefXY; out.bodyRefZ], ...
                'velocity', zeros(3, 1), 'euler', zeros(3, 1), 'bodyRate', zeros(3, 1), ...
                'jointPosition', jp, 'jointVelocity', zeros(4, 3), ...
                'measuredContact', true(4, 1));
            [~, cmd, ~] = updateWalkingForceController(ctrl, state, out, 0.002);
            testCase.verifySize(cmd.qDes, [4, 3]);
            testCase.verifySize(cmd.kp, [4, 3]);
            testCase.verifySize(cmd.tauFF, [4, 3]);
            testCase.verifyTrue(all(isfinite(cmd.tauFF), 'all'));
        end
    end
end
