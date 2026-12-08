classdef qddActuatorSimulinkTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(rootDir, 'plant', 'actuator')));
        end
    end
    methods (Test)
        function testLibraryBuildsAndLoads(testCase)
            modelPath = build_qdd_actuator_library();
            testCase.verifyTrue(isfile(modelPath));
            [~, modelName] = fileparts(modelPath);
            if ~bdIsLoaded(modelName), load_system(modelPath); end
            testCase.verifyEqual(get_param(modelName, 'BlockDiagramType'), 'library');
        end
    end
end
