function modelPath = build_tachikoma_3d_mb_closed_loop(modelName)
%BUILD_TACHIKOMA_3D_MB_CLOSED_LOOP Build the 4-leg 3-D sensor-only MIL harness.
%   The plant model reference exposes only sens/z. Estimation and control use
%   the packed measurement vector; truth z is logged for evaluation only.
%   Discrete estimation/control run at the 0.5 ms harness rate, and the 4-leg
%   controller wrapper decimates control updates to 1 kHz. The plant is the
%   continuous Simscape Multibody model, so the unit delays are the rate
%   transition between the continuous plant and the discrete controller.

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_3d_mb_closed_loop';
end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'plant')); addpath(fullfile(rootDir,'plant','multibody'));
addpath(fullfile(rootDir,'plant','actuator')); addpath(fullfile(rootDir,'plant','contact'));
addpath(fullfile(rootDir,'estimation')); addpath(fullfile(rootDir,'control'));
addpath(fullfile(rootDir,'control','mode'));
addpath(fullfile(rootDir,'evaluation')); addpath(fullfile(rootDir,'simulink'));
addpath(fullfile(rootDir,'simulink','multibody'));
plantPath = fullfile(rootDir,'simulink','multibody','tachikoma_3d_mb_plant.slx');
if ~isfile(plantPath)
    build_tachikoma_3d_multibody();
end
load_system(plantPath);
defineTachikomaBuses();
tachikomaScenarioDefaults();
if bdIsLoaded(modelName), close_system(modelName,0); end
modelPath = fullfile(rootDir,'simulink',[modelName '.slx']);
if isfile(modelPath), delete(modelPath); end
new_system(modelName); open_system(modelName);
set_param(modelName,'SolverType','Variable-step','Solver','ode23t','MaxStep','5e-4','RelTol','1e-5','StopTime','6.0', ...
    'PreLoadFcn','defineTachikomaBuses(); tachikomaScenarioDefaults();');

p = tachikoma3DParams(); cp = tachikomaController4LegParams();
est0 = initFrameEstimator3D(p); ctrl0 = initFrameController4Leg(cp); dt = 0.0005;

add_block('simulink/Ports & Subsystems/Model',[modelName '/3d multibody plant'], ...
    'ModelName','tachikoma_3d_mb_plant','Position',[620 160 760 270]);
add_block('simulink/Sources/Clock',[modelName '/time'],'Position',[40 600 80 630]);
add_block('simulink/Signal Routing/Mux',[modelName '/measurement source mux'],'Inputs','3','Position',[210 510 230 580]);
add_block('simulink/Sources/Constant',[modelName '/measurement scenario vector'],'Value','tachikomaScenarioMeasurementVector','Position',[40 650 100 680]);
addInterpreted(modelName,'multibody measurement conversion','sl3DMultibodyMeasurementVector',46,[290 510 390 580]);
add_block('simulink/Discrete/Unit Delay',[modelName '/estimator state delay'], ...
    'InitialCondition',mat2str(slPackFrameEstimator3D(est0),15),'SampleTime',num2str(dt),'Position',[40 270 80 320]);
add_block('simulink/Discrete/Unit Delay',[modelName '/controller state delay'], ...
    'InitialCondition',mat2str(slPackFrameController4Leg(ctrl0),15),'SampleTime',num2str(dt),'Position',[40 390 80 440]);
add_block('simulink/Discrete/Unit Delay',[modelName '/torque command delay'], ...
    'InitialCondition',mat2str(zeros(16,1),15),'SampleTime',num2str(dt),'Position',[40 110 80 170]);
add_block('simulink/Signal Routing/Mux',[modelName '/estimator input mux'],'Inputs','2','Position',[210 260 230 340]);
add_block('simulink/Signal Routing/Mux',[modelName '/controller input mux'],'Inputs','5','Position',[210 390 230 520]);
add_block('simulink/Sources/Constant',[modelName '/controller scenario vector'],'Value','tachikomaScenarioControllerVector','Position',[40 540 100 570]);
addInterpreted(modelName,'Sensor-only 3D Estimator','slEstimator3DVector',105,[290 260 380 340]);
addInterpreted(modelName,'4-leg Jump Controller (1 kHz)','slController4LegVector',60,[290 390 380 520]);
add_block('simulink/Signal Routing/Demux',[modelName '/controller output demux'], ...
    'Outputs','[12 16 6 16 1 1 1 6 1]','Position',[450 405 470 545]);
add_block('simulink/Signal Routing/Mux',[modelName '/supervisory controller state mux'],'Inputs','2','Position',[500 390 520 430]);

add_line(modelName,'3d multibody plant/1','measurement source mux/1','autorouting','on');
add_line(modelName,'time/1','measurement source mux/2','autorouting','on');
add_line(modelName,'measurement scenario vector/1','measurement source mux/3','autorouting','on');
add_line(modelName,'measurement source mux/1','multibody measurement conversion/1','autorouting','on');
add_line(modelName,'estimator state delay/1','estimator input mux/1','autorouting','on');
add_line(modelName,'multibody measurement conversion/1','estimator input mux/2','autorouting','on');
add_line(modelName,'estimator input mux/1','Sensor-only 3D Estimator/1','autorouting','on');
add_line(modelName,'Sensor-only 3D Estimator/1','estimator state delay/1','autorouting','on');
add_line(modelName,'controller state delay/1','controller input mux/1','autorouting','on');
add_line(modelName,'Sensor-only 3D Estimator/1','controller input mux/2','autorouting','on');
add_line(modelName,'torque command delay/1','controller input mux/3','autorouting','on');
add_line(modelName,'time/1','controller input mux/4','autorouting','on');
add_line(modelName,'controller scenario vector/1','controller input mux/5','autorouting','on');
add_line(modelName,'controller input mux/1','4-leg Jump Controller (1 kHz)/1','autorouting','on');
add_line(modelName,'4-leg Jump Controller (1 kHz)/1','controller output demux/1','autorouting','on');
add_line(modelName,'controller output demux/1','supervisory controller state mux/1','autorouting','on');
add_line(modelName,'controller output demux/8','supervisory controller state mux/2','autorouting','on');
add_line(modelName,'supervisory controller state mux/1','controller state delay/1','autorouting','on');
add_line(modelName,'controller output demux/2','torque command delay/1','autorouting','on');

% Convert the flat torque vector into TachikomaCommandBus elements.
add_block('simulink/Signal Routing/Demux',[modelName '/torque element demux'],'Outputs','[4 4 4 4]','Position',[150 100 170 190]);
add_line(modelName,'torque command delay/1','torque element demux/1','autorouting','on');
add_block('simulink/Signal Routing/Bus Creator',[modelName '/command bus creator'],'Inputs','4','OutDataTypeStr','Bus: TachikomaCommandBus','UseBusObject','on','BusObject','TachikomaCommandBus','NonVirtualBus','on','Position',[240 105 260 185]);
cmdNames={'hipRollTorqueCmd','hipPitchTorqueCmd','kneeTorqueCmd','wheelTorqueCmd'};
for k=1:4
    h=add_line(modelName,sprintf('torque element demux/%d',k),sprintf('command bus creator/%d',k),'autorouting','on');
    set(h,'Name',cmdNames{k});
end
add_line(modelName,'command bus creator/1','3d multibody plant/1','autorouting','on');

add_block('simulink/Sinks/Out1',[modelName '/measurement'],'Position',[520 535 550 555]);
add_block('simulink/Sinks/Out1',[modelName '/mode'],'Position',[520 555 550 575]);
add_block('simulink/Sinks/Out1',[modelName '/sens'],'Position',[820 170 850 190]);
add_block('simulink/Sinks/Out1',[modelName '/z'],'OutDataTypeStr','Bus: TachikomaTruthBus','UseBusObject','on','BusObject','TachikomaTruthBus','Position',[820 230 850 250]);
add_block('simulink/Sinks/Out1',[modelName '/est_state'],'Position',[450 300 480 320]);
add_block('simulink/Sinks/Out1',[modelName '/ctrl_out'],'Position',[520 460 550 480]);
add_block('simulink/Sinks/Out1',[modelName '/supervisor_mode'],'Position',[520 585 550 605]);
add_line(modelName,'multibody measurement conversion/1','measurement/1','autorouting','on');
add_line(modelName,'controller output demux/5','mode/1','autorouting','on');
add_line(modelName,'controller output demux/9','supervisor_mode/1','autorouting','on');
add_line(modelName,'3d multibody plant/1','sens/1','autorouting','on');
add_line(modelName,'3d multibody plant/2','z/1','autorouting','on');
add_line(modelName,'Sensor-only 3D Estimator/1','est_state/1','autorouting','on');
add_line(modelName,'4-leg Jump Controller (1 kHz)/1','ctrl_out/1','autorouting','on');
ann=Simulink.Annotation(modelName,['Truth z is evaluation-only. The estimator and controller receive ' ...
    'the packed measurement vector; the 4-leg controller converts equivalent-leg forces to joint ' ...
    'torques internally from encoder-side estimated joint positions.']);
ann.Position=[250 20 760 65];
save_system(modelName,modelPath);
fprintf('3D multibody closed-loop harness written: %s\n',modelPath);
end

function block = addInterpreted(modelName, name, functionName, outputWidth, position)
block = add_block('simulink/User-Defined Functions/Interpreted MATLAB Function',[modelName '/' name], ...
    'MATLABFcn',functionName,'OutputDimensions',num2str(outputWidth),'SampleTime','0.0005','Position',position);
end
