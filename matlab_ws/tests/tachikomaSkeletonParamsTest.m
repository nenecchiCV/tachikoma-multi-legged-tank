classdef tachikomaSkeletonParamsTest < matlab.unittest.TestCase

    methods (TestClassSetup)
        function addPlantToPath(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(rootDir, 'plant')));
        end
    end

    methods (Test)
        function testMassBudgetAlignment(testCase)
            skeleton = tachikomaSkeletonParams();
            testCase.verifyEqual(skeleton.massFrame, skeleton.massBudget.frameMassTarget, RelTol=0.05);
            testCase.verifyEqual(skeleton.massTotalWithShell, skeleton.massBudget.fullMassTarget, RelTol=0.05);
            testCase.verifyGreaterThanOrEqual(skeleton.actuatorMassRatioFull, 0.50);
            testCase.verifyLessThanOrEqual(skeleton.actuatorMassRatioFull, 0.57);
        end

        function testRigidBodiesHavePositiveDefiniteInertia(testCase)
            skeleton = tachikomaSkeletonParams();
            for k = 1:numel(skeleton.bodies)
                testCase.verifyGreaterThan(skeleton.bodies(k).mass, 0);
                testCase.verifyTrue(all(eig(skeleton.bodies(k).inertia) > 0), ...
                    sprintf('non-positive inertia in %s', skeleton.bodies(k).name));
            end
        end

        function testPlanarEquivalentDerivation(testCase)
            skeleton = tachikomaSkeletonParams();
            planar = skeleton.planar;
            testCase.verifyEqual(planar.legMin, 0.215, AbsTol=1e-12);
            testCase.verifyEqual(planar.legNom, 0.31, AbsTol=1e-12);
            testCase.verifyEqual(planar.legMax, 0.39, AbsTol=1e-12);
            testCase.verifyEqual(planar.hipX, 0.18, AbsTol=1e-12);
            testCase.verifyEqual(planar.mFrame, planar.mBody + 2 * planar.mFootPair, AbsTol=1e-12);
            testCase.verifyGreaterThan(planar.inertiaPitch, 0);
        end

        function testJointRanges(testCase)
            skeleton = tachikomaSkeletonParams();
            testCase.verifyEqual(diff(skeleton.joints.hipPitch.limitDeg), 120, AbsTol=1e-12);
            testCase.verifyEqual(skeleton.joints.hipRoll.axis, [1, 0, 0]);
            testCase.verifyEqual(skeleton.joints.knee.limitDeg, [25, 115]);
            testCase.verifyTrue(contains(skeleton.joints.knee.drive, "parallel"));
        end

        function testWheelDriveConfiguration(testCase)
            allWheel = tachikomaSkeletonParams("all");
            rearWheel = tachikomaSkeletonParams("rear");
            testCase.verifyEqual(allWheel.wheels.drivenMask, true(4, 1));
            testCase.verifyEqual(rearWheel.wheels.drivenMask, logical([0; 0; 1; 1]));
        end
    end
end
