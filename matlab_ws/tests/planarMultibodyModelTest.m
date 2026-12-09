classdef planarMultibodyModelTest < matlab.unittest.TestCase
    properties
        ModelName = 'tachikoma_planar_multibody'
    end

    methods (TestClassSetup)
        function addPathsAndBuild(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, 'plant')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, 'plant', 'actuator')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, 'plant', 'contact')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, 'plant', 'multibody')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, 'control')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, 'estimation')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(rootDir, 'simulink')));
            % Build into a temporary folder so the tracked .slx stays clean.
            tmp = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(tmp.Folder));
            modelPath = build_tachikoma_planar_multibody(testCase.ModelName, tmp.Folder);
            testCase.verifyTrue(isfile(modelPath));
            load_system(modelPath);
            set_param(testCase.ModelName, 'SimulationCommand', 'update');
        end
    end

    methods (TestClassTeardown)
        function closeModel(testCase)
            if bdIsLoaded(testCase.ModelName)
                close_system(testCase.ModelName, 0);
            end
        end
    end

    methods (Test)
        function testInitialKinematicsAndTruthBus(testCase)
            inputData = planarMultibodyStaticInput(testCase.ModelName, 0.08);
            simIn = Simulink.SimulationInput(testCase.ModelName);
            simIn = simIn.setExternalInput(inputData);
            set_param(testCase.ModelName, 'StopTime', '0.08');
            simOut = sim(simIn);

            sens = simOut.yout.get(1).Values;
            raw = squeeze(sens.Data);
            testCase.verifyEqual(size(raw, 1), 69);

            skeleton = tachikomaSkeletonParams();
            alpha = acos(skeleton.geometry.legRadialNominal / (2 * skeleton.geometry.thighLength));
            testCase.verifyEqual(raw(3, 1), skeleton.geometry.legRadialNominal + skeleton.geometry.wheelRadius, AbsTol=1e-9);
            testCase.verifyEqual(raw(7, 1), alpha, AbsTol=1e-6);
            testCase.verifyEqual(raw(8, 1), -2 * alpha, AbsTol=1e-6);
            testCase.verifyEqual(raw(9, 1), -alpha, AbsTol=1e-6);
            testCase.verifyEqual(raw(10, 1), 2 * alpha, AbsTol=1e-6);
            testCase.verifyEqual(raw(18, 1), skeleton.geometry.wheelRadius, AbsTol=1e-9);
            testCase.verifyEqual(raw(22, 1), skeleton.geometry.wheelRadius, AbsTol=1e-9);

            z = simOut.yout.get(2).Values;
            expectedFields = {'bodyPosition','bodyOrientationQuat','bodyLinearVelocity','bodyAngularVelocity', ...
                'footPosition','footVelocity','contactNormalForce','contactTangentForce','wallContactForce', ...
                'actuatorTorque','actuatorSaturation','actuatorPower'};
            testCase.verifyEqual(fieldnames(z), expectedFields(:));
            testCase.verifyEqual(size(z.footPosition.Data, 1), 4);
            testCase.verifyEqual(size(z.footPosition.Data, 2), 3);
            testCase.verifyEqual(size(z.actuatorTorque.Data, 1), 4);
            testCase.verifyEqual(size(z.actuatorTorque.Data, 2), 4);
        end

        function testStaticTorqueGeneratesSupport(testCase)
            inputData = planarMultibodyStaticInput(testCase.ModelName, 0.08);
            simIn = Simulink.SimulationInput(testCase.ModelName);
            simIn = simIn.setExternalInput(inputData);
            set_param(testCase.ModelName, 'StopTime', '0.08');
            simOut = sim(simIn);
            sens = simOut.yout.get(1).Values;
            raw = squeeze(sens.Data);
            time = sens.Time;
            k = find(time >= 0.04, 1);

            % The open-loop static torque is not a stabilizing controller, but
            % over the actuator/contact transient it must produce two positive
            % support loads and keep the body close to its initial height.
            frontNormal = raw(26, k) + raw(29, k);
            rearNormal = raw(32, k) + raw(35, k);
            testCase.verifyGreaterThan(frontNormal, 10);
            testCase.verifyGreaterThan(rearNormal, 10);
            testCase.verifyEqual(raw(3, k), 0.34, AbsTol=0.025);
        end

        function testWheelOdometryUsesAbsoluteRotation(testCase)
            % Modulate the support torques so the legs articulate while the
            % wheels stay planted. Absolute-rotation odometry must then agree
            % with the foot x-velocity truth; a wheel-relative reading would
            % report spurious rolling speed during articulation.
            tEnd = 0.6;
            inputData = planarMultibodyStaticInput(testCase.ModelName, tEnd);
            ts = (0:0.005:tEnd).';
            scale = 1 + 0.3 * sin(2 * pi * 1.5 * ts);
            for name = ["hipPitchTorqueCmd", "kneeTorqueCmd"]
                base = inputData{1}.(char(name)).Data;
                inputData{1}.(char(name)) = timeseries( ...
                    repmat(base(:, :, 1), 1, 1, numel(ts)) .* reshape(scale, 1, 1, []), ts);
            end
            simIn = Simulink.SimulationInput(testCase.ModelName);
            simIn = simIn.setExternalInput(inputData);
            set_param(testCase.ModelName, 'StopTime', num2str(tEnd, 15));
            simOut = sim(simIn);
            raw = squeeze(simOut.yout.get(1).Values.Data);
            time = simOut.yout.get(1).Values.Time;

            sensorParams = tachikomaFrameParams();
            sensorParams.imuAccelNoise = 0;
            sensorParams.imuGyroNoise = 0;
            sensorParams.imuAccelBias = [0; 0];
            sensorParams.imuGyroBias = 0;
            sensorParams.legLenNoise = 0;
            sensorParams.legAngNoise = 0;
            sensorParams.legLenRateNoise = 0;
            sensorParams.legAngRateNoise = 0;
            sensorParams.wheelSpeedNoise = 0;
            sensorParams.footForceNoise = 0;

            contact = tachikomaContactParams();
            errAbs = [];
            errRel = [];
            for k = 2:numel(time)
                meas = planarMultibodyMeasurement(raw(:, k), time(k), sensorParams);
                % Near-unloaded or actively skidding wheels can legitimately
                % slip; restrict the rolling agreement check to samples that
                % are firmly inside the friction cone.
                if ~all(meas.contact) || ~all(meas.normalForce > 15)
                    continue;
                end
                ftPair = [abs(raw(58, k)) + abs(raw(61, k)); ...
                          abs(raw(64, k)) + abs(raw(67, k))];
                if ~all(ftPair < 0.4 * contact.muDynamic * meas.normalForce)
                    continue;
                end
                jointRates = [abs(raw(11, k)) + abs(raw(12, k)); ...
                              abs(raw(14, k)) + abs(raw(15, k))];
                if ~all(jointRates > 0.01)
                    continue;
                end
                footVelX = [raw(19, k); raw(23, k)].';
                relReading = -sensorParams.skeleton.geometry.wheelRadius * ...
                    [raw(13, k); raw(16, k)].';
                errAbs(end+1, :) = abs(meas.wheelSpeed.' - footVelX);
                errRel(end+1, :) = abs(relReading - footVelX);
            end
            testCase.verifyGreaterThan(size(errAbs, 1), 10);
            testCase.verifyLessThan(mean(errAbs, 'all'), 0.01);
            testCase.verifyGreaterThan(mean(errRel, 'all'), 5 * mean(errAbs, 'all'));
        end

        function testJointLimitsBoundLegStroke(testCase)
            % Drive the leg pairs open-loop far past extension and crouch. The
            % spring-damper joint limits must hold the equivalent leg stroke
            % r = 2*l*cos(|qrel|/2) inside the skeleton range 0.22--0.39 m.
            tEnd = 0.7;
            skeleton = tachikomaSkeletonParams();
            l = skeleton.geometry.thighLength;
            alpha = acos(skeleton.geometry.legRadialNominal / (2 * l));
            inputData = planarMultibodyStaticInput(testCase.ModelName, tEnd);

            ts = [0, 0.30, 0.35, tEnd].';
            pPairSeq = [500; 500; -500; -500];
            hipSeq = zeros(numel(ts), 4);
            kneeSeq = zeros(numel(ts), 4);
            for k = 1:numel(ts)
                cmdF = legCommandToJointTorque(pPairSeq(k), 0, 0, [alpha, -alpha], ...
                    l, skeleton.geometry.wheelRadius, 2, 0.0, "world");
                cmdR = legCommandToJointTorque(pPairSeq(k), 0, 0, [-alpha, alpha], ...
                    l, skeleton.geometry.wheelRadius, 2, 0.0, "world");
                hipSeq(k,:) = [cmdF.hipPitchTorque(1), cmdF.hipPitchTorque(1), ...
                    cmdR.hipPitchTorque(1), cmdR.hipPitchTorque(1)];
                kneeSeq(k,:) = [cmdF.kneeTorque(1), cmdF.kneeTorque(1), ...
                    cmdR.kneeTorque(1), cmdR.kneeTorque(1)];
            end
            inputData{1}.hipPitchTorqueCmd = timeseries(permute(hipSeq.', [1 3 2]), ts);
            inputData{1}.kneeTorqueCmd = timeseries(permute(kneeSeq.', [1 3 2]), ts);

            simIn = Simulink.SimulationInput(testCase.ModelName);
            simIn = simIn.setExternalInput(inputData);
            set_param(testCase.ModelName, 'StopTime', num2str(tEnd, 15));
            simOut = sim(simIn);
            raw = squeeze(simOut.yout.get(1).Values.Data);

            rAll = 2 * l * cos([abs(raw(8, :)), abs(raw(10, :))] / 2);
            testCase.verifyGreaterThanOrEqual(min(rAll), 0.20);
            testCase.verifyLessThanOrEqual(max(rAll), 0.40);
            testCase.verifyLessThan(min(rAll), 0.24);
            testCase.verifyGreaterThan(max(rAll), 0.38);
        end

        function testFrictionTruthDuringWheelSpin(testCase)
            % Spinning the wheels past the friction cone must produce nonzero
            % tangent-force truth bounded by mu * N on every loaded wheel.
            tEnd = 0.6;
            inputData = planarMultibodyStaticInput(testCase.ModelName, tEnd);
            ts = [0, tEnd].';
            inputData{1}.wheelTorqueCmd = timeseries(repmat(0.6, 4, 1, 2), ts);
            simIn = Simulink.SimulationInput(testCase.ModelName);
            simIn = simIn.setExternalInput(inputData);
            set_param(testCase.ModelName, 'StopTime', num2str(tEnd, 15));
            simOut = sim(simIn);

            z = simOut.yout.get(2).Values;
            ft = z.contactTangentForce.Data;
            fn = z.contactNormalForce.Data;
            contact = tachikomaContactParams();
            ftMag = squeeze(sqrt(sum(ft.^2, 2)));
            fnLeg = squeeze(fn);
            loaded = fnLeg > 5;
            testCase.verifyGreaterThan(nnz(loaded), 50);
            testCase.verifyGreaterThan(max(ftMag(loaded)), 1.0);
            testCase.verifyLessThanOrEqual(max(ftMag(loaded) ./ fnLeg(loaded)), ...
                1.15 * contact.muStatic);
        end

        function testMaxTorqueExtensionJumpHeight(testCase)
            % Maximum-torque extension from the nominal posture. The body rise
            % must be the same order as the docs/plan/02 section 3.3 envelope
            % estimate for the GIM8108-8 (0.92--1.12 m ideal, r 0.22->0.39 m).
            tEnd = 0.6;
            skeleton = tachikomaSkeletonParams();
            l = skeleton.geometry.thighLength;
            alpha = acos(skeleton.geometry.legRadialNominal / (2 * l));
            inputData = planarMultibodyStaticInput(testCase.ModelName, tEnd);

            ts = [0, 0.05, tEnd].';
            pPairSeq = [1500; 1500; 1500];
            hipSeq = zeros(numel(ts), 4);
            kneeSeq = zeros(numel(ts), 4);
            for k = 1:numel(ts)
                cmdF = legCommandToJointTorque(pPairSeq(k), 0, 0, [alpha, -alpha], ...
                    l, skeleton.geometry.wheelRadius, 2, 0.0, "world");
                cmdR = legCommandToJointTorque(pPairSeq(k), 0, 0, [-alpha, alpha], ...
                    l, skeleton.geometry.wheelRadius, 2, 0.0, "world");
                hipSeq(k,:) = [cmdF.hipPitchTorque(1), cmdF.hipPitchTorque(1), ...
                    cmdR.hipPitchTorque(1), cmdR.hipPitchTorque(1)];
                kneeSeq(k,:) = [cmdF.kneeTorque(1), cmdF.kneeTorque(1), ...
                    cmdR.kneeTorque(1), cmdR.kneeTorque(1)];
            end
            inputData{1}.hipPitchTorqueCmd = timeseries(permute(hipSeq.', [1 3 2]), ts);
            inputData{1}.kneeTorqueCmd = timeseries(permute(kneeSeq.', [1 3 2]), ts);

            simIn = Simulink.SimulationInput(testCase.ModelName);
            simIn = simIn.setExternalInput(inputData);
            set_param(testCase.ModelName, 'StopTime', num2str(tEnd, 15));
            simOut = sim(simIn);
            sens = simOut.yout.get(1).Values;
            raw = squeeze(sens.Data);
            time = sens.Time;

            rise = max(raw(3, :)) - raw(3, 1);
            fn = squeeze(raw(26, :) + raw(29, :) + raw(32, :) + raw(35, :));
            testCase.verifyLessThan(min(fn(time > 0.05)), 1.0);
            testCase.verifyGreaterThan(rise, 0.3);
            testCase.verifyLessThan(rise, 1.5);
        end

        function testMeasurementConversionUsesForwardKinematics(testCase)
            inputData = planarMultibodyStaticInput(testCase.ModelName, 0.02);
            simIn = Simulink.SimulationInput(testCase.ModelName);
            simIn = simIn.setExternalInput(inputData);
            set_param(testCase.ModelName, 'StopTime', '0.02');
            simOut = sim(simIn);
            raw = squeeze(simOut.yout.get(1).Values.Data);
            rng(0);
            sensorParams = tachikomaFrameParams();
            sensorParams.imuAccelNoise = 0;
            sensorParams.imuGyroNoise = 0;
            sensorParams.imuAccelBias = [0; 0];
            sensorParams.imuGyroBias = 0;
            sensorParams.legLenNoise = 0;
            sensorParams.legAngNoise = 0;
            sensorParams.legLenRateNoise = 0;
            sensorParams.legAngRateNoise = 0;
            sensorParams.wheelSpeedNoise = 0;
            sensorParams.footForceNoise = 0;
            meas = planarMultibodyMeasurement(raw(:, 1), 0, sensorParams);

            skeleton = tachikomaSkeletonParams();
            testCase.verifyEqual(meas.legLen, repmat(skeleton.geometry.legRadialNominal, 2, 1), AbsTol=1e-9);
            testCase.verifyEqual(meas.legAng, zeros(2, 1), AbsTol=1e-9);
            testCase.verifyEqual(meas.legLenRate, zeros(2, 1), AbsTol=1e-9);
            testCase.verifyEqual(meas.legAngRate, zeros(2, 1), AbsTol=1e-9);
            testCase.verifyFalse(meas.contact(1));
            testCase.verifyFalse(meas.contact(2));
        end
    end
end
