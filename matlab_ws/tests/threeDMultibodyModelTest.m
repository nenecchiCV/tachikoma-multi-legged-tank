classdef threeDMultibodyModelTest < matlab.unittest.TestCase
    properties
        ModelName = 'tachikoma_3d_mb_plant_test'
    end

    methods (TestClassSetup)
        function addPathsAndBuild(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
            tmp = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(tmp.Folder));
            modelPath = build_tachikoma_3d_multibody(testCase.ModelName, tmp.Folder, 'tachikoma_3d_leg_library_test');
            testCase.verifyTrue(isfile(modelPath));
            load_system(modelPath);
            set_param(testCase.ModelName, 'SimulationCommand', 'update');
        end
    end

    methods (TestClassTeardown)
        function closeModel(testCase)
            for name = [string(testCase.ModelName), "tachikoma_3d_leg_library_test"]
                if bdIsLoaded(char(name))
                    close_system(char(name), 0);
                end
            end
        end
    end

    methods (Test)
        function testInitialKinematicsAndTruthBus(testCase)
            inputData = tachikoma3DStaticInput(testCase.ModelName, 0.08);
            simIn = Simulink.SimulationInput(testCase.ModelName);
            simIn = simIn.setExternalInput(inputData);
            set_param(testCase.ModelName, 'StopTime', '0.08');
            simOut = sim(simIn);

            sens = simOut.yout.get(1).Values;
            raw = squeeze(sens.Data);
            testCase.verifyEqual(size(raw, 1), 181);

            skeleton = tachikomaSkeletonParams();
            alpha = acos(skeleton.geometry.legRadialNominal / (2 * skeleton.geometry.thighLength));
            y0 = skeleton.geometry.legRadialNominal + skeleton.geometry.wheelRadius;
            testCase.verifyEqual(raw(17, 1), y0, AbsTol=1e-9);
            % First leg joints: hip roll 0, hip pitch +alpha, relative knee -2 alpha.
            testCase.verifyEqual(raw(22, 1), 0, AbsTol=1e-9);
            testCase.verifyEqual(raw(23, 1), alpha, AbsTol=1e-6);
            testCase.verifyEqual(raw(24, 1), -2 * alpha, AbsTol=1e-6);
            % Rear leg (leg 3) uses mirrored signs.
            base3 = 22 + 2 * 40;
            testCase.verifyEqual(raw(base3 + 1, 1), -alpha, AbsTol=1e-6);
            testCase.verifyEqual(raw(base3 + 2, 1), 2 * alpha, AbsTol=1e-6);
            % First foot sits at the FL hip x/lateral position on the ground.
            testCase.verifyEqual(raw(29, 1), 0.18, AbsTol=1e-9);
            testCase.verifyEqual(raw(30, 1), skeleton.geometry.wheelRadius, AbsTol=1e-9);
            testCase.verifyEqual(raw(31, 1), -0.13, AbsTol=1e-9);

            z = simOut.yout.get(2).Values;
            expectedFields = {'bodyPosition','bodyOrientationQuat','bodyLinearVelocity','bodyAngularVelocity', ...
                'footPosition','footVelocity','contactNormalForce','contactTangentForce','wallContactForce', ...
                'actuatorTorque','actuatorSaturation','actuatorPower'};
            testCase.verifyEqual(fieldnames(z), expectedFields(:));
            testCase.verifyEqual(size(z.footPosition.Data, 1), 4);
            testCase.verifyEqual(size(z.footPosition.Data, 2), 3);
            testCase.verifyEqual(size(z.actuatorTorque.Data, 1), 4);
            testCase.verifyEqual(size(z.actuatorTorque.Data, 2), 4);
            testCase.verifyEqual(squeeze(z.bodyOrientationQuat.Data(:, :, 1)), [1; 0; 0; 0], AbsTol=1e-6);
        end

        function testStaticTorqueGeneratesSupport(testCase)
            result = run_tachikoma_3d_open_loop(testCase.ModelName, 'static', 0.3);
            k = find(result.time >= 0.15, 1);
            testCase.verifyGreaterThan(min(result.metrics.contactNormalForce(:, k)), 10);
            testCase.verifyEqual(result.metrics.initialHeight, 0.34, AbsTol=1e-9);
            testCase.verifyLessThanOrEqual(abs(result.truth.bodyPosition.Data(3, 1, k) - 0.34), 0.03);
            testCase.verifyLessThanOrEqual(result.metrics.maxAbsRoll, deg2rad(6));
            testCase.verifyLessThanOrEqual(result.metrics.maxAbsPitch, deg2rad(6));
        end

        function testMassAndComConsistentWithSkeleton(testCase)
            % #13 acceptance: total mass and center of mass must match the
            % skeleton specification (#2). For the settled whole-robot system,
            % the time-averaged normal-force sum equals the total weight and
            % the left/right and front/rear partitions reflect the CoM.
            result = run_tachikoma_3d_open_loop(testCase.ModelName, 'static', 0.35);
            normal = result.metrics.contactNormalForce;
            time = result.time;
            idx = time >= 0.1 & time <= 0.35;
            skeleton = tachikomaSkeletonParams();
            meanTotal = mean(sum(normal(:, idx), 1));
            testCase.verifyEqual(meanTotal, skeleton.massFrame * 9.80665, RelTol=0.05);
            meanLeg = mean(normal(:, idx), 2);
            leftMean = meanLeg(1) + meanLeg(3);
            rightMean = meanLeg(2) + meanLeg(4);
            frontMean = meanLeg(1) + meanLeg(2);
            rearMean = meanLeg(3) + meanLeg(4);
            % The skeleton CoM is centered: opposite-side partitions share the
            % weight equally up to open-loop oscillation.
            testCase.verifyEqual(leftMean, rightMean, RelTol=0.06);
            testCase.verifyEqual(frontMean, rearMean, RelTol=0.06);
        end

        function testMeasurementConversionMatchesSensors(testCase)
            result = run_tachikoma_3d_open_loop(testCase.ModelName, 'static', 0.08);
            raw = result.raw;
            p = tachikoma3DParams();
            p.imuAccelNoise = 0; p.imuGyroNoise = 0;
            p.imuAccelBias = zeros(3, 1); p.imuGyroBias = zeros(3, 1);
            p.jointPositionNoise = 0; p.jointVelocityNoise = 0;
            p.wheelSpeedNoise = 0; p.footForceNoise = 0;
            meas0 = multibody3DMeasurement(raw(:, 1), 0, p);
            q0 = nominalJointPositions3D(p.skeleton);
            testCase.verifyEqual(meas0.jointPosition, q0, AbsTol=1e-9);
            testCase.verifyLessThanOrEqual(max(abs(meas0.jointVelocity), [], 'all'), 1e-6);
            testCase.verifyLessThanOrEqual(max(abs(meas0.imuGyro), [], 'all'), 1e-9);
            % Contact normal force needs penetration to develop; evaluate once
            % the initial transient has settled. Joint encoders stay close to
            % the nominal pose over this short window.
            k = find(result.time >= 0.04, 1);
            meas = multibody3DMeasurement(raw(:, k), result.time(k), p);
            testCase.verifyEqual(meas.jointPosition, q0, AbsTol=2e-2);
            testCase.verifyGreaterThan(min(meas.footNormalForce), 10);
            testCase.verifyTrue(all(meas.footContact));
            testCase.verifyLessThanOrEqual(max(abs(meas.wheelSpeed), [], 'all'), 1.0);
            % Settled specific force is gravity plus small contact oscillation.
            testCase.verifyGreaterThan(meas.imuAccel(3), 8.0);
            testCase.verifyLessThan(meas.imuAccel(3), 12.0);
            testCase.verifyLessThanOrEqual(norm(meas.imuAccel(1:2)), 0.5);
            % Far from the step: forward-only sparse sensor reports invalid.
            testCase.verifyFalse(meas.stepValid);
            testCase.verifyEqual(meas.stepDistance, inf);
        end

        function testSymmetricExtensionJump(testCase)
            result = run_tachikoma_3d_open_loop(testCase.ModelName, 'symmetricExtension', 0.7);
            testCase.verifyGreaterThan(result.metrics.maxHeightRise, 0.3);
            testCase.verifyLessThan(result.metrics.maxHeightRise, 1.5);
            testCase.verifyLessThan(result.metrics.minTotalNormalPost005, 1.0);
            testCase.verifyLessThanOrEqual(result.metrics.maxAbsRoll, deg2rad(25));
        end

        function testSideExtensionRollResponse(testCase)
            result = run_tachikoma_3d_open_loop(testCase.ModelName, 'sideExtension', 0.7);
            % Left-side legs extend: the left chassis is pushed up, i.e. positive
            % roll about the forward x axis in robot coordinates.
            testCase.verifyGreaterThan(result.metrics.maxAbsRoll, deg2rad(4));
            idx = find(abs(result.metrics.rollTrace) == result.metrics.maxAbsRoll, 1);
            testCase.verifyGreaterThan(result.metrics.rollTrace(idx), 0);
            % Left/right contact force symmetry must break strongly.
            normal = result.metrics.contactNormalForce;
            leftSum = normal(1, :) + normal(3, :);
            rightSum = normal(2, :) + normal(4, :);
            testCase.verifyGreaterThan(max(abs(leftSum - rightSum)), 20);
        end

        function testObliqueDropAsymmetricContact(testCase)
            result = run_tachikoma_3d_open_loop(testCase.ModelName, 'obliqueDrop', 0.7);
            normal = result.metrics.contactNormalForce;
            time = result.time;
            contactTime = zeros(4, 1);
            for leg = 1:4
                idx = find(normal(leg, :) > 5, 1);
                if isempty(idx)
                    contactTime(leg) = inf;
                else
                    contactTime(leg) = time(idx);
                end
            end
            % Positive initial roll lifts the left side: right legs touch down first.
            testCase.verifyLessThan(max(contactTime([2, 4])), min(contactTime([1, 3])));
            % Impact asymmetry must appear in peak normal forces.
            peakRight = max(max(normal(2, :)), max(normal(4, :)));
            peakLeftEarly = max(max(normal(1, time < max(contactTime([2, 4])) + 0.02)), ...
                max(normal(3, time < max(contactTime([2, 4])) + 0.02)));
            testCase.verifyGreaterThan(peakRight, peakLeftEarly + 5);
        end

        function testSymmetricJumpMatchesPlanar(testCase)
            % #13 acceptance: with left/right symmetric input the 3-D plant must
            % reproduce the planar plant jump height. Total extension force is
            % identical: 3-D uses 750 N per physical leg, planar uses 1500 N per
            % effective pair with doubled actuators.
            result3d = run_tachikoma_3d_open_loop(testCase.ModelName, 'symmetricExtension', 0.7);

            tmp = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(tmp.Folder));
            planarName = 'tachikoma_planar_cmp_test';
            planarPath = build_tachikoma_planar_multibody(planarName, tmp.Folder);
            load_system(planarPath);
            oc = onCleanup(@() close_system(planarName, 0));

            skeleton = tachikomaSkeletonParams();
            l = skeleton.geometry.thighLength;
            alpha = acos(skeleton.geometry.legRadialNominal / (2 * l));
            tEnd = 0.6;
            inputData = planarMultibodyStaticInput(planarName, tEnd);
            ts = [0, 0.05, tEnd].';
            pPairSeq = [1500; 1500; 1500];
            hipSeq = zeros(numel(ts), 4);
            kneeSeq = zeros(numel(ts), 4);
            for k = 1:numel(ts)
                cmdF = legCommandToJointTorque(pPairSeq(k), 0, 0, [alpha, -alpha], ...
                    l, skeleton.geometry.wheelRadius, 2, 0.0, "world");
                cmdR = legCommandToJointTorque(pPairSeq(k), 0, 0, [-alpha, alpha], ...
                    l, skeleton.geometry.wheelRadius, 2, 0.0, "world");
                hipSeq(k, :) = [cmdF.hipPitchTorque(1), cmdF.hipPitchTorque(1), ...
                    cmdR.hipPitchTorque(1), cmdR.hipPitchTorque(1)];
                kneeSeq(k, :) = [cmdF.kneeTorque(1), cmdF.kneeTorque(1), ...
                    cmdR.kneeTorque(1), cmdR.kneeTorque(1)];
            end
            inputData{1}.hipPitchTorqueCmd = timeseries(permute(hipSeq.', [1 3 2]), ts);
            inputData{1}.kneeTorqueCmd = timeseries(permute(kneeSeq.', [1 3 2]), ts);
            simIn = Simulink.SimulationInput(planarName);
            simIn = simIn.setExternalInput(inputData);
            set_param(planarName, 'StopTime', num2str(tEnd, 15));
            simOut = sim(simIn);
            rawPlanar = squeeze(simOut.yout.get(1).Values.Data);
            risePlanar = max(rawPlanar(3, :)) - rawPlanar(3, 1);

            fprintf(1, 'jump rise planar %.3f m vs 3D %.3f m\n', risePlanar, result3d.metrics.maxHeightRise);
            testCase.verifyEqual(result3d.metrics.maxHeightRise, risePlanar, RelTol=0.15);
        end

        function testSignalSeparationAudit(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            report = audit_3d_signal_separation(fullfile(rootDir));
            testCase.verifyTrue(report.passed, strjoin(report.violations, newline));
        end
    end
end
