classdef tachikomaJumpRobustnessTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testNormalForceMassCalibration(testCase)
            p = tachikoma3DParams();
            for scale = [0.90, 1.10]
                est = initFrameEstimator3D(p);
                meas = stationaryMassMeasurement(p, scale, est.jointPosition);
                for k = 1:500
                    est = updateFrameEstimator3D(est, meas, 0.0005, p);
                end
                testCase.verifyEqual(est.massScaleEstimate, scale, AbsTol=0.01);
                testCase.verifyGreaterThan(est.massEstimateConfidence, 0.9);
            end
        end

        function testEdgeTimeTriggerAdaptsToSpeed(testCase)
            p = tachikomaFrameParams();
            cp = tachikomaControllerParams('multibody');
            cp.useEdgeTimeTrigger = true;
            ctrl = initFrameController(cp);
            est = planarJumpEstimatorState(p);
            est.stepDist = 0.5001;
            est.footEdgeDistance = [0.574; 0.574; 0.920; 0.920];
            est.vx = 1.15;
            [ctrlFast, ~, ~] = updateFrameController(ctrl, est, 0.001, p, cp);
            testCase.verifyEqual(ctrlFast.mode, cp.modeCrouch);

            ctrl = initFrameController(cp);
            est.vx = 1.00;
            [ctrlSlow, ~, ~] = updateFrameController(ctrl, est, 0.001, p, cp);
            testCase.verifyEqual(ctrlSlow.mode, cp.modeDrive);
        end

        function testPitchRateAdvancesEdgeTimeWindow(testCase)
            p = tachikomaFrameParams();
            cp = tachikomaControllerParams('multibody');
            cp.useEdgeTimeTrigger = true;
            est = planarJumpEstimatorState(p);
            est.stepDist = 0.56;
            est.footEdgeDistance = [0.62; 0.62; 0.96; 0.96];
            est.vx = 1.20;

            ctrl = initFrameController(cp);
            est.omega = 0.0;
            [ctrlNeutral, ~, ~] = updateFrameController(ctrl, est, 0.001, p, cp);
            testCase.verifyEqual(ctrlNeutral.mode, cp.modeDrive);

            ctrl = initFrameController(cp);
            est.omega = 1.0;
            [ctrlNoseUp, ~, ~] = updateFrameController(ctrl, est, 0.001, p, cp);
            testCase.verifyEqual(ctrlNoseUp.mode, cp.modeCrouch);
        end

        function testRearFootBlendWaitsForRiserClearance(testCase)
            p = tachikomaFrameParams();
            cp = tachikomaController4LegParams('multibody');
            cp.useLandRearEdgeHold = true;
            ctrl = initFrameController(cp);
            ctrl.mode = cp.modeLand;
            ctrl.tMode = 0.10;
            ctrl.zGround = 0.40;
            ctrl.relXLand = 0.12;
            ctrl.relXLandFront = 0.10;
            ctrl.relXLandRear = 0.14;
            est = planarJumpEstimatorState(p);
            est.stepHeight = 0.40;
            est.z = 0.72;
            est.footEdgeDistance = [-0.10; -0.10; 0.01; 0.02];
            [~, ~, infoBefore] = updateFrameController(ctrl, est, 0.001, p, cp);
            testCase.verifyGreaterThan(infoBefore.relXDes(2), 0.135);

            est.footEdgeDistance = [-0.10; -0.10; -0.20; -0.20];
            [~, ~, infoAfter] = updateFrameController(ctrl, est, 0.001, p, cp);
            testCase.verifyEqual(infoAfter.relXDes(2), 0.0, AbsTol=1e-12);
        end

        function testMassScaleScalesVerticalSupportForce(testCase)
            p = tachikomaFrameParams();
            cp = tachikomaControllerParams('multibody');
            ctrl = initFrameController(cp);
            est = planarJumpEstimatorState(p);
            est.calibrated = false;
            est.massScale = 0.90;
            [~, uScaled, ~] = updateFrameController(ctrl, est, 0.001, p, cp);
            est.massScale = 1.0;
            ctrl = initFrameController(cp);
            [~, uNominal, ~] = updateFrameController(ctrl, est, 0.001, p, cp);
            testCase.verifyEqual(sum(uScaled(1:2)) / sum(uNominal(1:2)), 0.95, AbsTol=1e-12);
        end
    end
end

function meas = stationaryMassMeasurement(p, scale, jointPosition)
meas = struct();
meas.t = 0.0;
meas.imuAccel = [0.0; 0.0; p.g] + p.imuAccelBias;
meas.imuGyro = p.imuGyroBias;
meas.jointPosition = jointPosition;
meas.jointVelocity = zeros(4, 3);
meas.wheelSpeed = zeros(4, 1);
meas.footNormalForce = repmat(scale * p.skeleton.massFrame * p.g / 4, 4, 1);
meas.footContact = true(4, 1);
meas.stepDistance = inf;
meas.stepHeight = 0.0;
meas.stepValid = false;
end

function est = planarJumpEstimatorState(p)
est = struct();
est.calibrated = true;
est.stepKnown = true;
est.stepDist = 0.5;
est.stepHeight = 0.4;
est.vx = 1.1;
est.vz = 0.0;
est.z = p.legNom;
est.theta = 0.0;
est.omega = 0.0;
est.airTime = 0.0;
est.anyContact = true;
est.contact = [true; true];
est.bothContacts = true;
est.len = [p.legNom; p.legNom];
est.legLenPairMin = [p.legNom; p.legNom];
est.lenRate = [0.0; 0.0];
est.meanLen = p.legNom;
est.meanLenRate = 0.0;
est.relX = [0.0; 0.0];
est.relVX = [0.0; 0.0];
est.massScale = 1.0;
est.footEdgeDistance = inf(4, 1);
end
