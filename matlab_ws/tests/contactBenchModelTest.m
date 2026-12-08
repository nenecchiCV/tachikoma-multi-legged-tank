classdef contactBenchModelTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addContactPath(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(rootDir, 'plant', 'contact')));
        end
    end
    methods (Test)
        function testBenchesBuildCompileAndRun(testCase)
            tmp = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            paths = build_contact_benches(tmp.Folder);
            testCase.verifyEqual(numel(paths), 2);
            for k = 1:numel(paths)
                testCase.verifyTrue(isfile(paths(k)));
                [~, modelName] = fileparts(paths(k));
                load_system(paths(k));
                set_param(modelName, 'SimulationCommand', 'update');
                simOut = sim(modelName, 'StopTime', '0.05');
                testCase.verifyClass(simOut, 'Simulink.SimulationOutput');
                close_system(modelName, 0);
            end
        end
    end
end
