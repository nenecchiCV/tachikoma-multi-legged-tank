classdef qddActuatorSimulinkTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(rootDir, 'plant', 'actuator')));
        end
    end
    methods (Test)
        function testLibraryBuildsAndSimulates(testCase)
            tmp = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            libName = 'tachikoma_qdd_actuator_library_test';
            modelPath = build_qdd_actuator_library(libName, tmp.Folder);
            testCase.verifyTrue(isfile(modelPath));
            testCase.addTeardown(@() closeIfLoaded(libName));
            load_system(modelPath);
            testCase.verifyEqual(get_param(libName, 'BlockDiagramType'), 'library');
            testCase.verifyEqual(get_param([libName '/QDD Actuator'], 'BlockType'), 'SubSystem');

            % Drive the library block with a command above the peak torque.
            harness = 'qdd_actuator_harness_test';
            testCase.addTeardown(@() closeIfLoaded(harness));
            new_system(harness);
            add_block([libName '/QDD Actuator'], [harness '/actuator']);
            add_block('simulink/Sources/Constant', [harness '/cmd'], 'Value', '100');
            add_block('simulink/Sources/Constant', [harness '/speed'], 'Value', '0');
            add_block('simulink/Sinks/Out1', [harness '/tau']);
            add_block('simulink/Sinks/Out1', [harness '/limit']);
            add_block('simulink/Sinks/Out1', [harness '/power']);
            add_line(harness, 'cmd/1', 'actuator/1');
            add_line(harness, 'speed/1', 'actuator/2');
            add_line(harness, 'actuator/1', 'tau/1');
            add_line(harness, 'actuator/2', 'limit/1');
            add_line(harness, 'actuator/3', 'power/1');
            set_param(harness, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
                'FixedStep', '0.0005', 'StopTime', '0.1', 'SaveFormat', 'Array');
            simOut = sim(harness);
            y = simOut.get('yout');
            p = qddActuatorParams('GIM8108-8');
            tauLimit = p.peakTorque * p.voltageDerating;
            testCase.verifyEqual(y(end, 2), tauLimit, AbsTol=1e-9);
            testCase.verifyEqual(y(end, 1), tauLimit, RelTol=1e-3);
        end
    end
end

function closeIfLoaded(name)
if bdIsLoaded(name)
    close_system(name, 0);
end
end
