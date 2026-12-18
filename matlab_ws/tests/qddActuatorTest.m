classdef qddActuatorTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(rootDir, 'plant'), IncludingSubfolders=true));
        end
    end
    methods (Test)
        function testStaticAndNoLoadLimits(testCase)
            p = qddActuatorParams('GIM8108-8');
            testCase.verifyEqual(qddTorqueEnvelope(p, 0), p.peakTorque * p.voltageDerating, AbsTol=1e-12);
            testCase.verifyEqual(qddTorqueEnvelope(p, p.noLoadSpeed), 0, AbsTol=1e-12);
            testCase.verifyEqual(qddTorqueEnvelope(p, 2 * p.noLoadSpeed), 0, AbsTol=1e-12);
        end
        function testPowerLimit(testCase)
            p = qddActuatorParams('GIM8108-8');
            w = 0.8 * p.noLoadSpeed;
            testCase.verifyLessThanOrEqual(qddTorqueEnvelope(p, w) * w / p.voltageDerating, p.powerLimit + 1e-9);
        end
        function testVariantSwitch(testCase)
            a4 = qddActuatorParams('GIM8108-8');
            a2 = qddActuatorParams('GIM6010-8');
            testCase.verifyEqual(a4.peakTorque, 22.0, AbsTol=1e-12);
            testCase.verifyEqual(a2.peakTorque, 11.0, AbsTol=1e-12);
            testCase.verifyGreaterThan(a2.noLoadSpeedRpm, a4.noLoadSpeedRpm);
        end
        function testParallelKneeMap(testCase)
            qmap = parallelKneeActuatorMap(0.22, 0.0, 0.20);
            forcePerTorque = 1 / (0.20 * sin(acos(0.22 / 0.40)));
            testCase.verifyEqual(qmap.forcePerMotorTorque, forcePerTorque, RelTol=1e-12);
            testCase.verifyEqual(88 / forcePerTorque, 14.7, RelTol=0.03);
        end
        function testSaturationFlag(testCase)
            p = qddActuatorParams('GIM8108-8');
            [~, inside] = qddActuatorStep(0, 1.0, 0, 5e-4, p);
            [~, outside] = qddActuatorStep(0, 100.0, 0, 5e-4, p);
            testCase.verifyFalse(inside.saturated);
            testCase.verifyTrue(outside.saturated);
            testCase.verifyEqual(outside.tauCmdLimited, outside.tauLimit, AbsTol=1e-12);
        end
        function testLegMassEquivalentKeepsQuarterMass(testCase)
            ideal = estimateJumpHeightEnvelope('GIM8108-8', false);
            withLegs = estimateJumpHeightEnvelope('GIM8108-8', true);
            % Leg segments are part of the quarter mass; stance push-off moves
            % them slower than the body, so the equivalent mass is lower.
            testCase.verifyLessThan(withLegs.massPerLeg, ideal.massPerLeg);
            testCase.verifyGreaterThan(withLegs.massPerLeg, ideal.massPerLeg - 0.28);
        end
        function testWheelHubSelectionForFR01(testCase)
            wheelRadius = 0.03;
            wheelSpeedAt2ms = 2.0 / wheelRadius;
            repeatMax = qddActuatorParams('RepeatMax24-27Hub');
            gm3506 = qddActuatorParams('GM3506-2Hub');
            repeatSurfaceSpeed = repeatMax.noLoadSpeedRpm * pi * 2 * wheelRadius / 60;
            repeatLoss = repeatMax.coulombFriction * tanh(wheelSpeedAt2ms / 0.02) + ...
                repeatMax.viscousFriction * wheelSpeedAt2ms;
            gmLoss = gm3506.coulombFriction * tanh(wheelSpeedAt2ms / 0.02) + ...
                gm3506.viscousFriction * wheelSpeedAt2ms;
            testCase.verifyGreaterThan(repeatSurfaceSpeed * repeatMax.voltageDerating, 2.0);
            testCase.verifyGreaterThan(qddTorqueEnvelope(repeatMax, wheelSpeedAt2ms), 0.44);
            testCase.verifyGreaterThan(repeatMax.continuousTorque - repeatLoss, 0.22);
            testCase.verifyLessThan(gm3506.continuousTorque - gmLoss, 0.22);
            testCase.verifyLessThanOrEqual(repeatMax.mass, 0.085);
        end
        function testJumpEnvelopeEstimate(testCase)
            a4 = estimateJumpHeightEnvelope('GIM8108-8', false);
            a2 = estimateJumpHeightEnvelope('GIM6010-8', false);
            testCase.verifyGreaterThan(a4.centerRise, 0.52);
            testCase.verifyGreaterThan(a2.centerRise, 0.35);
            testCase.verifyGreaterThan(a4.centerRise, a2.centerRise);
        end
    end
end
