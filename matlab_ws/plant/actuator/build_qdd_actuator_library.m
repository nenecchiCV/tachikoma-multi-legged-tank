function modelPath = build_qdd_actuator_library(modelName)
%BUILD_QDD_ACTUATOR_LIBRARY Build the reusable QDD actuator Simulink library.
if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_qdd_actuator_library';
end
rootDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(rootDir, 'plant', 'actuator'));
modelPath = fullfile(rootDir, 'plant', 'actuator', [modelName '.slx']);
if bdIsLoaded(modelName), close_system(modelName, 0); end
if isfile(modelPath), delete(modelPath); end
new_system(modelName, 'Library');
open_system(modelName);
set_param(modelName, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '0.0005', 'StopTime', '0.2', 'Lock', 'off');

add_block('simulink/Sources/In1', [modelName '/torque command'], 'Position', [40 80 70 100]);
add_block('simulink/Sources/In1', [modelName '/output speed'], 'Position', [40 135 70 155]);
add_block('simulink/Discrete/Unit Delay', [modelName '/torque state'], ...
    'InitialCondition', '0', 'SampleTime', '0.0005', 'Position', [440 220 480 250]);
add_block('simulink/Sources/Constant', [modelName '/variant 1=A4 2=A2'], ...
    'Value', '1', 'Position', [40 235 100 260]);
add_block('simulink/Sources/Constant', [modelName '/sample time'], ...
    'Value', '0.0005', 'Position', [40 285 100 310]);
add_block('simulink/Signal Routing/Mux', [modelName '/input mux'], ...
    'Inputs', '5', 'Position', [150 90 175 300]);
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', ...
    [modelName '/QDD torque-speed envelope'], 'MATLABFcn', 'slQddActuatorStepVector', ...
    'OutputDimensions', '4', 'SampleTime', '0.0005', 'Position', [230 140 340 230]);
add_block('simulink/Signal Routing/Demux', [modelName '/output demux'], ...
    'Outputs', '4', 'Position', [390 135 410 235]);
add_block('simulink/Sinks/Out1', [modelName '/output torque'], 'Position', [510 135 540 155]);
add_block('simulink/Sinks/Out1', [modelName '/torque limit'], 'Position', [510 175 540 195]);
add_block('simulink/Sinks/Out1', [modelName '/mechanical power'], 'Position', [510 285 540 305]);

add_line(modelName, 'torque command/1', 'input mux/1', 'autorouting', 'on');
add_line(modelName, 'output speed/1', 'input mux/2', 'autorouting', 'on');
add_line(modelName, 'torque state/1', 'input mux/3', 'autorouting', 'on');
add_line(modelName, 'variant 1=A4 2=A2/1', 'input mux/4', 'autorouting', 'on');
add_line(modelName, 'sample time/1', 'input mux/5', 'autorouting', 'on');
add_line(modelName, 'input mux/1', 'QDD torque-speed envelope/1', 'autorouting', 'on');
add_line(modelName, 'QDD torque-speed envelope/1', 'output demux/1', 'autorouting', 'on');
add_line(modelName, 'output demux/1', 'output torque/1', 'autorouting', 'on');
add_line(modelName, 'output demux/2', 'torque state/1', 'autorouting', 'on');
add_line(modelName, 'output demux/3', 'torque limit/1', 'autorouting', 'on');
add_line(modelName, 'output demux/4', 'mechanical power/1', 'autorouting', 'on');
set_param(modelName, 'Lock', 'on');
save_system(modelName, modelPath);
end
