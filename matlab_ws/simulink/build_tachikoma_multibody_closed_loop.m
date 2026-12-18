function modelPath = build_tachikoma_multibody_closed_loop(modelName)
%BUILD_TACHIKOMA_MULTIBODY_CLOSED_LOOP Build the multibody sensor-only MIL harness.
%   The plant model reference exposes only sens/z. Estimation and control use
%   the packed measurement vector; truth z is logged for evaluation only.

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_multibody_closed_loop';
end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'plant')); addpath(fullfile(rootDir,'plant','multibody'));
addpath(fullfile(rootDir,'plant','actuator')); addpath(fullfile(rootDir,'plant','contact'));
addpath(fullfile(rootDir,'estimation')); addpath(fullfile(rootDir,'control'));
addpath(fullfile(rootDir,'evaluation')); addpath(fullfile(rootDir,'simulink'));
plantPath = fullfile(rootDir,'plant','multibody','tachikoma_planar_multibody.slx');
if ~isfile(plantPath)
    build_tachikoma_planar_multibody();
end
load_system(plantPath);
defineTachikomaBuses();
if bdIsLoaded(modelName), close_system(modelName,0); end
modelPath = fullfile(rootDir,'simulink',[modelName '.slx']);
if isfile(modelPath), delete(modelPath); end
new_system(modelName); open_system(modelName);
set_param(modelName,'SolverType','Variable-step','Solver','ode23t','MaxStep','5e-4','RelTol','1e-5','StopTime','6.0', ...
    'PreLoadFcn','defineTachikomaBuses(); tachikomaScenarioDefaults();');

p = tachikomaFrameParams(); cp = tachikomaControllerParams();
est0 = initFrameEstimator(p); ctrl0 = initFrameController(cp); dt = 0.0005;

add_block('simulink/Ports & Subsystems/Model',[modelName '/planar multibody plant'], ...
    'ModelName','tachikoma_planar_multibody','Position',[620 160 760 270]);
add_block('simulink/Sources/Clock',[modelName '/time'],'Position',[40 600 80 630]);
add_block('simulink/Signal Routing/Mux',[modelName '/measurement source mux'],'Inputs','2','Position',[210 510 230 580]);
addInterpreted(modelName,'multibody measurement conversion','slPlanarMultibodyMeasurementVector',21,[290 510 390 580]);
add_block('simulink/Discrete/Unit Delay',[modelName '/estimator state delay'], ...
    'InitialCondition',mat2str(slPackFrameEstimator(est0),15),'SampleTime',num2str(dt),'Position',[40 270 80 320]);
add_block('simulink/Discrete/Unit Delay',[modelName '/controller state delay'], ...
    'InitialCondition',mat2str(slPackFrameController(ctrl0),15),'SampleTime',num2str(dt),'Position',[40 390 80 440]);
add_block('simulink/Discrete/Unit Delay',[modelName '/actuator command delay'], ...
    'InitialCondition',mat2str(zeros(6,1),15),'SampleTime',num2str(dt),'Position',[40 110 80 170]);
add_block('simulink/Discrete/Unit Delay',[modelName '/torque command delay'], ...
    'InitialCondition',mat2str(zeros(16,1),15),'SampleTime',num2str(dt),'Position',[390 110 430 180]);
add_block('simulink/Signal Routing/Mux',[modelName '/estimator input mux'],'Inputs','2','Position',[210 260 230 340]);
add_block('simulink/Signal Routing/Mux',[modelName '/controller input mux'],'Inputs','4','Position',[210 390 230 520]);
add_block('simulink/Signal Routing/Mux',[modelName '/torque conversion mux'],'Inputs','3','Position',[210 80 230 160]);
add_block('simulink/Signal Routing/Selector',[modelName '/estimated pitch select'], ...
    'IndexOptionArray',{'Index vector (dialog)'},'IndexParamArray',{'3'}, ...
    'InputPortWidth','41','Position',[450 235 500 265]);
addInterpreted(modelName,'Sensor-only Estimator','slEstimatorVector',41,[290 260 380 340]);
addInterpreted(modelName,'Jump Controller (1 kHz)','slMultibodyControllerVector',20,[290 390 380 520]);
addInterpreted(modelName,'actuator command out','slCtrlUOut',6,[450 455 520 495]);
addInterpreted(modelName,'force to joint torque conversion','slPlanarForceCommandVector',16,[290 80 380 160]);
addInterpreted(modelName,'controller state out','slCtrlStateOut',11,[450 390 520 425]);
addInterpreted(modelName,'mode out','slCtrlModeOut',1,[450 525 520 550]);

add_line(modelName,'planar multibody plant/1','measurement source mux/1','autorouting','on');
add_line(modelName,'time/1','measurement source mux/2','autorouting','on');
add_line(modelName,'measurement source mux/1','multibody measurement conversion/1','autorouting','on');
add_line(modelName,'estimator state delay/1','estimator input mux/1','autorouting','on');
add_line(modelName,'multibody measurement conversion/1','estimator input mux/2','autorouting','on');
add_line(modelName,'estimator input mux/1','Sensor-only Estimator/1','autorouting','on');
add_line(modelName,'Sensor-only Estimator/1','estimator state delay/1','autorouting','on');
add_line(modelName,'controller state delay/1','controller input mux/1','autorouting','on');
add_line(modelName,'Sensor-only Estimator/1','controller input mux/2','autorouting','on');
add_line(modelName,'actuator command delay/1','controller input mux/3','autorouting','on');
add_line(modelName,'time/1','controller input mux/4','autorouting','on');
add_line(modelName,'controller input mux/1','Jump Controller (1 kHz)/1','autorouting','on');
add_line(modelName,'Jump Controller (1 kHz)/1','actuator command out/1','autorouting','on');
add_line(modelName,'Jump Controller (1 kHz)/1','controller state out/1','autorouting','on');
add_line(modelName,'Jump Controller (1 kHz)/1','mode out/1','autorouting','on');
add_line(modelName,'controller state out/1','controller state delay/1','autorouting','on');
add_line(modelName,'actuator command out/1','actuator command delay/1','autorouting','on');
add_line(modelName,'actuator command out/1','torque conversion mux/1','autorouting','on');
add_line(modelName,'planar multibody plant/1','torque conversion mux/2','autorouting','on');
add_line(modelName,'Sensor-only Estimator/1','estimated pitch select/1','autorouting','on');
add_line(modelName,'estimated pitch select/1','torque conversion mux/3','autorouting','on');
add_line(modelName,'torque conversion mux/1','force to joint torque conversion/1','autorouting','on');
add_line(modelName,'force to joint torque conversion/1','torque command delay/1','autorouting','on');

% Convert the flat torque vector into TachikomaCommandBus elements.
add_block('simulink/Signal Routing/Demux',[modelName '/torque element demux'],'Outputs','[4 4 4 4]','Position',[470 100 490 190]);
add_line(modelName,'torque command delay/1','torque element demux/1','autorouting','on');
add_block('simulink/Signal Routing/Bus Creator',[modelName '/command bus creator'],'Inputs','4','OutDataTypeStr','Bus: TachikomaCommandBus','UseBusObject','on','BusObject','TachikomaCommandBus','NonVirtualBus','on','Position',[540 105 560 185]);
cmdNames={'hipRollTorqueCmd','hipPitchTorqueCmd','kneeTorqueCmd','wheelTorqueCmd'};
for k=1:4
    h=add_line(modelName,sprintf('torque element demux/%d',k),sprintf('command bus creator/%d',k),'autorouting','on');
    set(h,'Name',cmdNames{k});
end
add_line(modelName,'command bus creator/1','planar multibody plant/1','autorouting','on');

add_block('simulink/Sinks/Out1',[modelName '/measurement'],'Position',[520 535 550 555]);
add_block('simulink/Sinks/Out1',[modelName '/mode'],'Position',[560 525 590 545]);
add_block('simulink/Sinks/Out1',[modelName '/sens'],'Position',[820 170 850 190]);
add_block('simulink/Sinks/Out1',[modelName '/z'],'OutDataTypeStr','Bus: TachikomaTruthBus','UseBusObject','on','BusObject','TachikomaTruthBus','Position',[820 230 850 250]);
add_block('simulink/Sinks/Out1',[modelName '/est_state'],'Position',[450 300 480 320]);
add_block('simulink/Sinks/Out1',[modelName '/u_cmd'],'Position',[560 455 590 475]);
add_line(modelName,'multibody measurement conversion/1','measurement/1','autorouting','on');
add_line(modelName,'mode out/1','mode/1','autorouting','on');
add_line(modelName,'planar multibody plant/1','sens/1','autorouting','on');
add_line(modelName,'planar multibody plant/2','z/1','autorouting','on');
add_line(modelName,'Sensor-only Estimator/1','est_state/1','autorouting','on');
add_line(modelName,'actuator command out/1','u_cmd/1','autorouting','on');
ann=Simulink.Annotation(modelName,['Truth z is evaluation-only. The estimator and controller receive ' ...
    'the packed measurement vector; commands pass through equivalent-leg to joint-torque conversion.']);
ann.Position=[250 20 760 65];
save_system(modelName,modelPath);
fprintf('Multibody closed-loop harness written: %s\n',modelPath);
end

function block = addInterpreted(modelName, name, functionName, outputWidth, position)
block = add_block('simulink/User-Defined Functions/Interpreted MATLAB Function',[modelName '/' name], ...
    'MATLABFcn',functionName,'OutputDimensions',num2str(outputWidth),'SampleTime','0.0005','Position',position);
end
