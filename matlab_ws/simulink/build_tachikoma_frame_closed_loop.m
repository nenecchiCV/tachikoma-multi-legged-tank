function modelPath = build_tachikoma_frame_closed_loop(modelName)
%BUILD_TACHIKOMA_FRAME_CLOSED_LOOP Build the Simulink fixed-step MIL harness.
%   The block diagram keeps the same information boundary as the script MIL:
%   truth enters the sensor model only, while estimation and control operate
%   on packed measurement/state vectors. Dynamics and control algorithms are
%   shared with the MATLAB implementation rather than duplicated.

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_frame_closed_loop';
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'plant'));
addpath(fullfile(rootDir, 'estimation'));
addpath(fullfile(rootDir, 'control'));
addpath(fullfile(rootDir, 'evaluation'));
addpath(fullfile(rootDir, 'simulink'));

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
modelPath = fullfile(rootDir, 'simulink', [modelName '.slx']);
if isfile(modelPath)
    delete(modelPath);
end

p = tachikomaFrameParams();
cp = tachikomaControllerParams();
x0 = initialFrameState(p);
est0 = initFrameEstimator(p);
ctrl0 = initFrameController(cp);
dt = 0.0005;

new_system(modelName);
open_system(modelName);
set_param(modelName, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', num2str(dt, '%.16g'), ...
    'StopTime', '6.0', ...
    'SimulationMode', 'normal');

% Discrete states.
add_block('simulink/Discrete/Unit Delay', [modelName '/x truth delay'], ...
    'InitialCondition', mat2str(x0, 15), 'SampleTime', num2str(dt, '%.16g'), ...
    'Position', [50 95 90 135]);
add_block('simulink/Discrete/Unit Delay', [modelName '/estimator state delay'], ...
    'InitialCondition', mat2str(slPackFrameEstimator(est0), 15), 'SampleTime', num2str(dt, '%.16g'), ...
    'Position', [50 235 90 275]);
add_block('simulink/Discrete/Unit Delay', [modelName '/controller state delay'], ...
    'InitialCondition', mat2str(slPackFrameController(ctrl0), 15), 'SampleTime', num2str(dt, '%.16g'), ...
    'Position', [50 365 90 405]);
add_block('simulink/Discrete/Unit Delay', [modelName '/actuator command delay'], ...
    'InitialCondition', mat2str(zeros(6, 1), 15), 'SampleTime', num2str(dt, '%.16g'), ...
    'Position', [50 485 90 525]);
add_block('simulink/Sources/Clock', [modelName '/time'], ...
    'Position', [40 590 80 620]);

% Vector multiplexers.
add_block('simulink/Signal Routing/Mux', [modelName '/plant input mux'], ...
    'Inputs', '2', 'Position', [210 85 235 145]);
add_block('simulink/Signal Routing/Mux', [modelName '/sensor input mux'], ...
    'Inputs', '3', 'Position', [210 175 235 255]);
add_block('simulink/Signal Routing/Mux', [modelName '/estimator input mux'], ...
    'Inputs', '2', 'Position', [210 305 235 365]);
add_block('simulink/Signal Routing/Mux', [modelName '/controller input mux'], ...
    'Inputs', '4', 'Position', [210 425 235 535]);

% Algorithm blocks. Interpreted MATLAB Function blocks intentionally call the
% same source files as the script MIL to avoid maintaining two controllers.
addInterpreted(modelName, 'Frame Plant (2 kHz)', 'slPlantStepVector', 20, [300 85 380 145]);
addInterpreted(modelName, 'Sensor Model', 'slSensorVector', 21, [300 175 380 255]);
addInterpreted(modelName, 'Sensor-only Estimator', 'slEstimatorVector', 41, [300 305 380 365]);
addInterpreted(modelName, 'Jump Controller (1 kHz)', 'slControllerVector', 20, [300 425 380 535]);

addInterpreted(modelName, 'controller state out', 'slCtrlStateOut', 11, [460 390 540 430]);
addInterpreted(modelName, 'actuator command out', 'slCtrlUOut', 6, [460 465 540 505]);
addInterpreted(modelName, 'mode out', 'slCtrlModeOut', 1, [460 545 540 575]);
addInterpreted(modelName, 'height reference out', 'slCtrlZRefOut', 1, [460 590 540 620]);
addInterpreted(modelName, 'speed reference out', 'slCtrlVDesOut', 1, [460 635 540 665]);

% Main discrete loop.
add_line(modelName, 'x truth delay/1', 'plant input mux/1', 'autorouting', 'on');
add_line(modelName, 'actuator command out/1', 'plant input mux/2', 'autorouting', 'on');
add_line(modelName, 'plant input mux/1', 'Frame Plant (2 kHz)/1', 'autorouting', 'on');
add_line(modelName, 'Frame Plant (2 kHz)/1', 'x truth delay/1', 'autorouting', 'on');

% Sensors see the actuator command applied during the preceding integration
% step, matching the ordering in the script MIL and avoiding an algebraic loop.
add_line(modelName, 'x truth delay/1', 'sensor input mux/1', 'autorouting', 'on');
add_line(modelName, 'actuator command delay/1', 'sensor input mux/2', 'autorouting', 'on');
add_line(modelName, 'time/1', 'sensor input mux/3', 'autorouting', 'on');
add_line(modelName, 'sensor input mux/1', 'Sensor Model/1', 'autorouting', 'on');

% Estimator feedback.
add_line(modelName, 'estimator state delay/1', 'estimator input mux/1', 'autorouting', 'on');
add_line(modelName, 'Sensor Model/1', 'estimator input mux/2', 'autorouting', 'on');
add_line(modelName, 'estimator input mux/1', 'Sensor-only Estimator/1', 'autorouting', 'on');
add_line(modelName, 'Sensor-only Estimator/1', 'estimator state delay/1', 'autorouting', 'on');

% Controller feedback and output extraction.
add_line(modelName, 'controller state delay/1', 'controller input mux/1', 'autorouting', 'on');
add_line(modelName, 'Sensor-only Estimator/1', 'controller input mux/2', 'autorouting', 'on');
add_line(modelName, 'actuator command delay/1', 'controller input mux/3', 'autorouting', 'on');
add_line(modelName, 'time/1', 'controller input mux/4', 'autorouting', 'on');
add_line(modelName, 'controller input mux/1', 'Jump Controller (1 kHz)/1', 'autorouting', 'on');
add_line(modelName, 'Jump Controller (1 kHz)/1', 'controller state out/1', 'autorouting', 'on');
add_line(modelName, 'Jump Controller (1 kHz)/1', 'actuator command out/1', 'autorouting', 'on');
add_line(modelName, 'Jump Controller (1 kHz)/1', 'mode out/1', 'autorouting', 'on');
add_line(modelName, 'Jump Controller (1 kHz)/1', 'height reference out/1', 'autorouting', 'on');
add_line(modelName, 'Jump Controller (1 kHz)/1', 'speed reference out/1', 'autorouting', 'on');
add_line(modelName, 'controller state out/1', 'controller state delay/1', 'autorouting', 'on');
add_line(modelName, 'actuator command out/1', 'actuator command delay/1', 'autorouting', 'on');

% Root outports for regression comparison.
add_block('simulink/Sinks/Out1', [modelName '/x_truth'], 'Position', [610 90 640 110]);
add_block('simulink/Sinks/Out1', [modelName '/u_cmd'], 'Position', [610 470 640 490]);
add_block('simulink/Sinks/Out1', [modelName '/mode'], 'Position', [610 548 640 568]);
add_block('simulink/Sinks/Out1', [modelName '/est_state'], 'Position', [610 315 640 335]);
add_block('simulink/Sinks/Out1', [modelName '/measurement'], 'Position', [610 200 640 220]);
add_block('simulink/Sinks/Out1', [modelName '/z_ref'], 'Position', [610 595 640 615]);
add_block('simulink/Sinks/Out1', [modelName '/v_des'], 'Position', [610 640 640 660]);
add_line(modelName, 'x truth delay/1', 'x_truth/1', 'autorouting', 'on');
add_line(modelName, 'actuator command out/1', 'u_cmd/1', 'autorouting', 'on');
add_line(modelName, 'mode out/1', 'mode/1', 'autorouting', 'on');
add_line(modelName, 'Sensor-only Estimator/1', 'est_state/1', 'autorouting', 'on');
add_line(modelName, 'Sensor Model/1', 'measurement/1', 'autorouting', 'on');
add_line(modelName, 'height reference out/1', 'z_ref/1', 'autorouting', 'on');
add_line(modelName, 'speed reference out/1', 'v_des/1', 'autorouting', 'on');

% Labels document the truth/evaluation boundary directly in the model.
annotationObj = Simulink.Annotation(modelName, ...
    ['Truth state is available only to the plant, sensor model, and output logging. ', ...
     'Estimator and controller consume packed sensor-derived vectors.']);
annotationObj.Position = [230 20 600 70];

save_system(modelName, modelPath);
fprintf('Simulink MIL model written: %s\n', modelPath);
end

function block = addInterpreted(modelName, name, functionName, outputWidth, position)
block = add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', ...
    [modelName '/' name], ...
    'MATLABFcn', functionName, ...
    'OutputDimensions', num2str(outputWidth), ...
    'SampleTime', '0.0005', ...
    'Position', position);
end
