function modelPath = build_tachikoma_rl_closed_loop(modelName)
%BUILD_TACHIKOMA_RL_CLOSED_LOOP Build the RL standing policy MIL harness.
%   Same plant and measurement boundary as the 4-leg jump harness, with the
%   walking estimation layer (issue #49) and the Isaac Lab standing policy
%   controller (issue #52) in the loop. Truth z is evaluation-only; the
%   policy observation is built exclusively from estimator-interface
%   signals. Discrete estimation/control run at the 0.5 ms harness rate and
%   the controller decimates policy updates to the 50 Hz training rate.

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_rl_closed_loop';
end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'plant')); addpath(fullfile(rootDir,'plant','multibody'));
addpath(fullfile(rootDir,'plant','actuator')); addpath(fullfile(rootDir,'plant','contact'));
addpath(fullfile(rootDir,'estimation')); addpath(fullfile(rootDir,'estimation','walking'));
addpath(fullfile(rootDir,'control'));
addpath(fullfile(rootDir,'rl'));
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
set_param(modelName,'SolverType','Variable-step','Solver','ode23t','MaxStep','5e-4','RelTol','1e-5','StopTime','5.0', ...
    'PreLoadFcn','defineTachikomaBuses(); tachikomaScenarioDefaults();');

dt = 0.0005;
est0 = initWalkingEstimator('ekfOptions', struct( ...
    'initialJointPosition', nominalJointPositions3D(), ...
    'initialPosition', [0.0; 0.0; 0.34]));
ctrl0 = initStandingRlController();

add_block('simulink/Ports & Subsystems/Model',[modelName '/3d multibody plant'], ...
    'ModelName','tachikoma_3d_mb_plant','Position',[620 160 760 270]);
add_block('simulink/Sources/Clock',[modelName '/time'],'Position',[40 600 80 630]);
add_block('simulink/Signal Routing/Mux',[modelName '/measurement source mux'],'Inputs','3','Position',[210 510 230 580]);
add_block('simulink/Sources/Constant',[modelName '/measurement scenario vector'],'Value','tachikomaScenarioMeasurementVector','Position',[40 650 100 680]);
addInterpreted(modelName,'multibody measurement conversion','sl3DMultibodyMeasurementVector',46,[290 510 390 580]);

add_block('simulink/Discrete/Unit Delay',[modelName '/estimator state delay'], ...
    'InitialCondition',mat2str(slPackWalkingEstimator(est0),15),'SampleTime',num2str(dt),'Position',[40 270 80 320]);
add_block('simulink/Discrete/Unit Delay',[modelName '/controller state delay'], ...
    'InitialCondition',mat2str(slPackStandingRlController(ctrl0),15),'SampleTime',num2str(dt),'Position',[40 390 80 440]);
add_block('simulink/Discrete/Unit Delay',[modelName '/torque command delay'], ...
    'InitialCondition',mat2str(zeros(16,1),15),'SampleTime',num2str(dt),'Position',[40 110 80 170]);

add_block('simulink/Signal Routing/Mux',[modelName '/estimator input mux'],'Inputs','2','Position',[210 260 230 340]);
add_block('simulink/Signal Routing/Mux',[modelName '/controller input mux'],'Inputs','4','Position',[210 390 230 530]);
addInterpreted(modelName,'Walking Estimator (2 kHz)','slWalkingEstimatorVector',486,[290 260 380 340]);
addInterpreted(modelName,'RL Standing Controller','slStandingRlControllerVector',66,[290 390 380 530]);
add_block('simulink/Signal Routing/Demux',[modelName '/controller output demux'], ...
    'Outputs','[48 16 1 1]','Position',[450 420 470 520]);

add_line(modelName,'3d multibody plant/1','measurement source mux/1','autorouting','on');
add_line(modelName,'time/1','measurement source mux/2','autorouting','on');
add_line(modelName,'measurement scenario vector/1','measurement source mux/3','autorouting','on');
add_line(modelName,'measurement source mux/1','multibody measurement conversion/1','autorouting','on');

add_line(modelName,'estimator state delay/1','estimator input mux/1','autorouting','on');
add_line(modelName,'multibody measurement conversion/1','estimator input mux/2','autorouting','on');
add_line(modelName,'estimator input mux/1','Walking Estimator (2 kHz)/1','autorouting','on');
add_line(modelName,'Walking Estimator (2 kHz)/1','estimator state delay/1','autorouting','on');

add_line(modelName,'controller state delay/1','controller input mux/1','autorouting','on');
add_line(modelName,'Walking Estimator (2 kHz)/1','controller input mux/2','autorouting','on');
add_line(modelName,'multibody measurement conversion/1','controller input mux/3','autorouting','on');
add_line(modelName,'time/1','controller input mux/4','autorouting','on');
add_line(modelName,'controller input mux/1','RL Standing Controller/1','autorouting','on');
add_line(modelName,'RL Standing Controller/1','controller output demux/1','autorouting','on');
add_line(modelName,'controller output demux/1','controller state delay/1','autorouting','on');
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
add_block('simulink/Sinks/Out1',[modelName '/sens'],'Position',[820 170 850 190]);
add_block('simulink/Sinks/Out1',[modelName '/z'],'OutDataTypeStr','Bus: TachikomaTruthBus','UseBusObject','on','BusObject','TachikomaTruthBus','Position',[820 230 850 250]);
add_block('simulink/Sinks/Out1',[modelName '/est_state'],'Position',[450 300 480 320]);
add_block('simulink/Sinks/Out1',[modelName '/ctrl_out'],'Position',[520 460 550 480]);
add_block('simulink/Sinks/Out1',[modelName '/estop'],'Position',[520 500 550 520]);
add_line(modelName,'multibody measurement conversion/1','measurement/1','autorouting','on');
add_line(modelName,'3d multibody plant/1','sens/1','autorouting','on');
add_line(modelName,'3d multibody plant/2','z/1','autorouting','on');
add_line(modelName,'Walking Estimator (2 kHz)/1','est_state/1','autorouting','on');
add_line(modelName,'RL Standing Controller/1','ctrl_out/1','autorouting','on');
add_line(modelName,'controller output demux/4','estop/1','autorouting','on');
ann=Simulink.Annotation(modelName,['Truth z is evaluation-only. The walking estimator and the Isaac ' ...
    'standing policy controller receive only the packed estimator-interface measurement vector. ' ...
    'Policy inference runs at the 50 Hz training control rate; torque commands are held between updates.']);
ann.Position=[250 20 760 65];
save_system(modelName,modelPath);
fprintf('RL standing closed-loop harness written: %s\n',modelPath);
end

function block = addInterpreted(modelName, name, functionName, outputWidth, position)
block = add_block('simulink/User-Defined Functions/Interpreted MATLAB Function',[modelName '/' name], ...
    'MATLABFcn',functionName,'OutputDimensions',num2str(outputWidth),'SampleTime','0.0005','Position',position);
end
