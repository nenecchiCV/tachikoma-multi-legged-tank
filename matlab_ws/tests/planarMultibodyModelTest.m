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
            modelPath = build_tachikoma_planar_multibody(testCase.ModelName);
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
            testCase.verifyEqual(size(raw, 1), 57);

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
