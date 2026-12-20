classdef stage1ModeInterfaceTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testSupervisoryModeTransitions(testCase)
            modes = tachikomaModeConstants();
            manager = initTachikomaModeManager();
            command = struct('modeRequest', modes.requestWalk, 'estop', false, ...
                'recoveryRequest', false, 'jumpRequest', false, 'bodyVelocityX', 0.0);
            estStatus = struct('postureStable', true, 'gaitBlendActive', false, ...
                'jumpActive', false, 'jumpComplete', false, 'jumpFault', false, ...
                'transitionTime', 0.20);

            [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            testCase.verifyEqual(status.mode, modes.walkStanding);
            command.bodyVelocityX = 0.2;
            [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            testCase.verifyEqual(status.mode, modes.walkWalking);

            command.modeRequest = modes.requestDrive;
            [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            testCase.verifyEqual(status.mode, modes.transition);
            testCase.verifyEqual(status.targetMode, modes.driveCruise);
            for k = 1:250
                [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            end
            testCase.verifyEqual(status.mode, modes.driveCruise);
            testCase.verifyTrue(status.wheelDriveEnable);

            command.jumpRequest = true;
            estStatus.jumpActive = true;
            [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            testCase.verifyEqual(status.mode, modes.driveJump);
            command.jumpRequest = false;
            estStatus.jumpComplete = true;
            [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            testCase.verifyEqual(status.mode, modes.driveCruise);

            command.estop = true;
            [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            testCase.verifyEqual(status.mode, modes.estop);
            testCase.verifyFalse(status.torqueEnable);
            testCase.verifyTrue(status.zeroEffort);

            command.estop = false;
            command.recoveryRequest = true;
            command.modeRequest = modes.requestStand;
            estStatus.jumpComplete = false;
            [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            testCase.verifyEqual(status.mode, modes.recovery);
            for k = 1:250
                [manager, status] = updateTachikomaModeManager(manager, command, estStatus, 0.001);
            end
            testCase.verifyEqual(status.mode, modes.stand);
            testCase.verifyTrue(status.torqueEnable);
        end

        function testBusShapedSupervisoryCommand(testCase)
            modes = tachikomaModeConstants();
            manager = initTachikomaModeManager();
            command = tachikomaSupervisoryCommand(modes.requestWalk, ...
                bodyVelocityCommand=[0.2, 0.0, 0.0].');
            [manager, status] = updateTachikomaModeManager(manager, command, struct(), 0.001);
            testCase.verifyEqual(status.mode, modes.walkStanding);
            [~, status] = updateTachikomaModeManager(manager, command, struct(), 0.001);
            testCase.verifyEqual(status.mode, modes.walkWalking);
        end

        function testEstopIsAcceptedFromEveryMode(testCase)
            modes = tachikomaModeConstants();
            allModes = [modes.stand, modes.walkStanding, modes.walkWalking, modes.walkGaitBlend, ...
                modes.driveCruise, modes.driveJump, modes.transition, modes.recovery];
            for k = 1:numel(allModes)
                manager = initTachikomaModeManager(allModes(k));
                [~, status] = updateTachikomaModeManager(manager, struct('estop', true), struct(), 0.001);
                testCase.verifyEqual(status.mode, modes.estop);
                testCase.verifyFalse(status.torqueEnable);
                testCase.verifyTrue(status.zeroEffort);
            end
        end

        function testMitConversionIsExactForLegacyPureTorque(testCase)
            torque = struct( ...
                'hipRollTorqueCmd', [1; -2; 3; -4], ...
                'hipPitchTorqueCmd', [5; 6; -7; 8], ...
                'kneeTorqueCmd', [9; -10; 11; 12], ...
                'wheelTorqueCmd', [-13; 14; 15; -16]);
            q = reshape((1:12).' * 0.01, 4, 3);
            qd = -0.2 * q;
            wheelSpeed = [10; 11; 12; 13];
            mit = tachikomaTorqueCommandToMitBus(torque, q, qd, wheelSpeed);
            back = tachikomaMitBusToTorqueCommand(mit, q, qd, wheelSpeed);

            testCase.verifyEqual(back.hipRollTorqueCmd, torque.hipRollTorqueCmd, AbsTol=1e-14);
            testCase.verifyEqual(back.hipPitchTorqueCmd, torque.hipPitchTorqueCmd, AbsTol=1e-14);
            testCase.verifyEqual(back.kneeTorqueCmd, torque.kneeTorqueCmd, AbsTol=1e-14);
            testCase.verifyEqual(back.wheelTorqueCmd, torque.wheelTorqueCmd, AbsTol=1e-14);
            testCase.verifyEqual(mit.qDes, q, AbsTol=1e-15);
            testCase.verifyEqual(mit.qdDes, qd, AbsTol=1e-15);
        end

        function testMitConversionImplementsPdPlusFeedforward(testCase)
            torque = struct( ...
                'hipRollTorqueCmd', zeros(4, 1), ...
                'hipPitchTorqueCmd', zeros(4, 1), ...
                'kneeTorqueCmd', ones(4, 1), ...
                'wheelTorqueCmd', zeros(4, 1));
            q = zeros(4, 3);
            qd = zeros(4, 3);
            wheelSpeed = zeros(4, 1);
            options = struct('kp', 10 * ones(4, 3), 'kd', ones(4, 3), ...
                'wheelSpeedKp', 2 * ones(4, 1), 'wheelSpeedCmd', 5 * ones(4, 1));
            mit = tachikomaTorqueCommandToMitBus(torque, q, qd, wheelSpeed, options);
            back = tachikomaMitBusToTorqueCommand(mit, q, qd, wheelSpeed);
            testCase.verifyEqual(back.kneeTorqueCmd, ones(4, 1), AbsTol=1e-14);
            testCase.verifyEqual(back.wheelTorqueCmd, 10 * ones(4, 1), AbsTol=1e-14);
        end

        function testExtendedBusesAreDefined(testCase)
            buses = defineTachikomaBuses();
            required = {'TachikomaSupervisoryCommandBus', 'TachikomaJointMitCommandBus', ...
                'TachikomaWheelCommandBus', 'TachikomaModeStatusBus'};
            for k = 1:numel(required)
                testCase.verifyTrue(isfield(buses, required{k}));
                testCase.verifyNotEmpty(buses.(required{k}).Elements);
            end
            names = {buses.TachikomaJointMitCommandBus.Elements.Name};
            testCase.verifyTrue(all(ismember({'qDes', 'qdDes', 'kp', 'kd', 'tauFF'}, names)));
            jointDims = buses.TachikomaJointMitCommandBus.Elements(strcmp(names, 'qDes')).Dimensions;
            testCase.verifyEqual(jointDims, [4, 3]);
        end

        function testControllerVectorCarriesSupervisoryState(testCase)
            p = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            est = initFrameEstimator3D(tachikoma3DParams());
            ctrl = initFrameController4Leg(cp);
            in = [slPackFrameController4Leg(ctrl); slPackFrameEstimator3D(est); zeros(16, 1); 0.0; zeros(69, 1)];
            out = slController4LegVector(in);
            testCase.verifyEqual(numel(out), 60);
            testCase.verifyTrue(all(isfinite(out(1:60))));
            testCase.verifyEqual(out(60), tachikomaModeConstants().driveCruise);
            ctrlVectorFromOutput = [out(1:12); out(54:59)];
            ctrlRoundTrip = slUnpackFrameController4Leg(ctrlVectorFromOutput);
            testCase.verifyEqual(ctrlRoundTrip.planar.mode, out(51));
            testCase.verifyEqual(ctrlRoundTrip.supervisor.mode, out(54));
            testCase.verifyEqual(numel(slPackFrameController4Leg(ctrlRoundTrip)), 18);
        end

        function testContactForceQpBenchmarkContract(testCase)
            benchmark = benchmarkTachikomaQpSolvers(4, 1, 1);
            testCase.verifyEqual(width(benchmark.table), 15);
            testCase.verifyTrue(benchmark.allQuadprogOptimal);
            testCase.verifyLessThan(benchmark.maxEqualityResidual, 1e-8);
            testCase.verifyLessThan(benchmark.maxInequalityViolation, 1e-7);
            testCase.verifyEqual(benchmark.activeSetImplementation, "tachikomaActiveSetQP");
            testCase.verifyTrue(benchmark.allActiveSetOptimal);
            testCase.verifyLessThan(benchmark.maxSolutionDiffColdWarm, 1e-8);
            testCase.verifyLessThan(benchmark.maxSolutionDiffQuadprog, 1e-6);
            testCase.verifyLessThan(benchmark.coldMedianUs, 20000.0);
        end
    end
end
