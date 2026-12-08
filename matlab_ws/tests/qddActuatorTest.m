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
        function testJumpEnvelopeEstimate(testCase)
            a4 = estimateJumpHeightEnvelope('GIM8108-8', false);
            a2 = estimateJumpHeightEnvelope('GIM6010-8', false);
            testCase.verifyGreaterThan(a4.centerRise, 0.52);
            testCase.verifyGreaterThan(a2.centerRise, 0.35);
            testCase.verifyGreaterThan(a4.centerRise, a2.centerRise);
        end
    end
end
