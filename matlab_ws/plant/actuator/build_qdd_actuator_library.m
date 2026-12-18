function modelPath = build_qdd_actuator_library(modelName, outputDir)
%BUILD_QDD_ACTUATOR_LIBRARY Build the reusable QDD actuator Simulink library.
%   The library holds one subsystem block, "QDD Actuator", with inputs
%   (torque command, output speed) and outputs (output torque, torque limit,
%   mechanical power). OUTPUTDIR defaults to plant/actuator.
if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_qdd_actuator_library';
end
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(rootDir, 'plant', 'actuator'));
addpath(fullfile(rootDir, 'simulink'));
if nargin < 2 || isempty(outputDir)
    outputDir = fullfile(rootDir, 'plant', 'actuator');
end
modelPath = fullfile(char(outputDir), [modelName '.slx']);
if bdIsLoaded(modelName), close_system(modelName, 0); end
if isfile(modelPath), delete(modelPath); end
new_system(modelName, 'Library');
set_param(modelName, 'Lock', 'off', 'PreLoadFcn', 'tachikomaScenarioDefaults');
sys = [modelName '/QDD Actuator'];
add_block('built-in/Subsystem', sys, 'Position', [100 80 260 200]);

add_block('simulink/Sources/In1', [sys '/torque command'], 'Position', [40 80 70 100]);
add_block('simulink/Sources/In1', [sys '/output speed'], 'Position', [40 135 70 155]);
add_block('simulink/Discrete/Unit Delay', [sys '/torque state'], ...
    'InitialCondition', '0', 'SampleTime', '0.0005', 'Position', [440 220 480 250]);
add_block('simulink/Sources/Constant', [sys '/variant 1=A4 2=A2 3=GM 4=RM'], ...
    'Value', 'tachikomaLegActuatorVariant', 'Position', [40 235 100 260]);
add_block('simulink/Sources/Constant', [sys '/sample time'], ...
    'Value', '0.0005', 'Position', [40 285 100 310]);
add_block('simulink/Sources/Constant', [sys '/friction scale'], ...
    'Value', 'tachikomaActuatorFrictionScale', 'Position', [40 335 100 360]);
add_block('simulink/Sources/Constant', [sys '/wheel friction scale'], ...
    'Value', 'tachikomaWheelActuatorFrictionScale', 'Position', [40 385 100 410]);
add_block('simulink/Signal Routing/Mux', [sys '/input mux'], ...
    'Inputs', '7', 'Position', [150 90 175 390]);
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', ...
    [sys '/QDD torque-speed envelope'], 'MATLABFcn', 'slQddActuatorStepVector', ...
    'OutputDimensions', '4', 'SampleTime', '0.0005', 'Position', [230 140 340 230]);
add_block('simulink/Signal Routing/Demux', [sys '/output demux'], ...
    'Outputs', '4', 'Position', [390 135 410 235]);
add_block('simulink/Sinks/Out1', [sys '/output torque'], 'Position', [510 135 540 155]);
add_block('simulink/Sinks/Out1', [sys '/torque limit'], 'Position', [510 175 540 195]);
add_block('simulink/Sinks/Out1', [sys '/mechanical power'], 'Position', [510 285 540 305]);

add_line(sys, 'torque command/1', 'input mux/1', 'autorouting', 'on');
add_line(sys, 'output speed/1', 'input mux/2', 'autorouting', 'on');
add_line(sys, 'torque state/1', 'input mux/3', 'autorouting', 'on');
add_line(sys, 'variant 1=A4 2=A2 3=GM 4=RM/1', 'input mux/4', 'autorouting', 'on');
add_line(sys, 'sample time/1', 'input mux/5', 'autorouting', 'on');
add_line(sys, 'friction scale/1', 'input mux/6', 'autorouting', 'on');
add_line(sys, 'wheel friction scale/1', 'input mux/7', 'autorouting', 'on');
add_line(sys, 'input mux/1', 'QDD torque-speed envelope/1', 'autorouting', 'on');
add_line(sys, 'QDD torque-speed envelope/1', 'output demux/1', 'autorouting', 'on');
add_line(sys, 'output demux/1', 'output torque/1', 'autorouting', 'on');
add_line(sys, 'output demux/2', 'torque state/1', 'autorouting', 'on');
add_line(sys, 'output demux/3', 'torque limit/1', 'autorouting', 'on');
add_line(sys, 'output demux/4', 'mechanical power/1', 'autorouting', 'on');
set_param(modelName, 'Lock', 'on');
save_system(modelName, modelPath);
close_system(modelName, 0);
end
