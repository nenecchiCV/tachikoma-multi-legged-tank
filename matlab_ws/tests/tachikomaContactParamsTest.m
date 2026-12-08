classdef tachikomaContactParamsTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addContactPath(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(rootDir, 'plant', 'contact')));
        end
    end
    methods (Test)
        function testStaticPenetrationMatchesMilOrder(testCase)
            c = tachikomaContactParams();
            pairPenetration = (2 * 0.08 * 9.81) / 18000;
            testCase.verifyEqual(pairPenetration, 8.71e-5, RelTol=0.02);
            testCase.verifyEqual(c.groundStiffness, 9000, AbsTol=1e-12);
        end
        function testDropBenchSettles(testCase)
            out = run_contact_drop_bench(0.12, 0.08, 0.8);
            testCase.verifyLessThan(out.oscillationStd, 1e-5);
            testCase.verifyEqual(0.03 - out.finalZ, out.staticPenetration, RelTol=0.35);
            testCase.verifyGreaterThan(out.peakNormalForce, 0.08 * 9.81);
        end
        function testWallBenchLogsForce(testCase)
            out = run_contact_wall_bench(0.7, 0.08, 0.35);
            testCase.verifyGreaterThan(out.peakWallForce, 0);
            testCase.verifyLessThan(out.finalVelocity, 0.7);
        end
    end
end
