function modelPath = build_tachikoma_walking_closed_loop(modelName)
%BUILD_TACHIKOMA_WALKING_CLOSED_LOOP Build the walking MIL harness.
%   Same plant and measurement boundary as the jump and RL harnesses, with
%   the walking estimation layer (#49) and the walking integration
%   controller of issue #53 in the loop: planner (#50), stance/swing force
%   allocation (#51), supervisory mode manager (#43), and the wheel
%   position lock of the walking mode. Truth z is evaluation-only; the
%   controller and estimator receive exclusively estimator-interface
%   signals (C-02). The discrete feedback rate is the 1 kHz torque-loop
%   rate of the mode interface specification; planner and force allocation
%   decimate internally to 100 Hz and 500 Hz.
%
%   The walking scenario arrives through the workspace variable
%   TACHIKOMAWALKINGSCENARIOVEC (48 wide, tachikomaWalkingScenarioVector
%   layout) so parsim workers stay independent of base workspace state.
%   Controller/estimator initial conditions are compiled from the default
%   scenario; per-scenario tuning overrides are constants and are
%   reconstructed inside the wrappers from the scenario vector itself.

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_walking_closed_loop';
end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'plant')); addpath(fullfile(rootDir,'plant','multibody'));
addpath(fullfile(rootDir,'plant','actuator')); addpath(fullfile(rootDir,'plant','contact'));
addpath(fullfile(rootDir,'estimation')); addpath(fullfile(rootDir,'estimation','walking'));
addpath(fullfile(rootDir,'control')); addpath(fullfile(rootDir,'control','mode'));
addpath(fullfile(rootDir,'control','walking')); addpath(fullfile(rootDir,'control','qp'));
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
set_param(modelName,'SolverType','Variable-step','Solver','ode23t','MaxStep','5e-4','RelTol','1e-5','StopTime','10.0', ...
    'PreLoadFcn','defineTachikomaBuses(); tachikomaScenarioDefaults();');

dt = 0.001;
defaultWalkingVec = tachikomaWalkingScenarioVector(struct());
est0 = initWalkingEstimator('ekfOptions', struct( ...
    'initialJointPosition', nominalJointPositions3D(), ...
    'initialPosition', [0.0; 0.0; 0.34]));
ctrl0 = initWalkingControllerState(defaultWalkingVec);

add_block('simulink/Ports & Subsystems/Model',[modelName '/3d multibody plant'], ...
    'ModelName','tachikoma_3d_mb_plant','Position',[620 160 760 270]);
add_block('simulink/Sources/Clock',[modelName '/time'],'Position',[40 600 80 630]);
add_block('simulink/Signal Routing/Mux',[modelName '/measurement source mux'],'Inputs','3','Position',[210 510 230 580]);
add_block('simulink/Sources/Constant',[modelName '/measurement scenario vector'],'Value','tachikomaScenarioMeasurementVector','Position',[40 650 100 680]);
addInterpreted(modelName,'multibody measurement conversion','sl3DMultibodyMeasurementVector',46,[290 510 390 580],dt);
add_block('simulink/Sources/Constant',[modelName '/walking scenario vector'],'Value','tachikomaWalkingScenarioVec','Position',[40 700 100 730]);

% Discrete state feedback delays.
add_block('simulink/Discrete/Unit Delay',[modelName '/estimator state delay'], ...
    'InitialCondition',mat2str(slPackWalkingEstimator(est0),15),'SampleTime',num2str(dt),'Position',[40 270 80 320]);
add_block('simulink/Discrete/Unit Delay',[modelName '/controller state delay'], ...
    'InitialCondition',mat2str(slPackWalkingController(ctrl0),15),'SampleTime',num2str(dt),'Position',[40 390 80 440]);
add_block('simulink/Discrete/Unit Delay',[modelName '/torque command delay'], ...
    'InitialCondition',mat2str(zeros(16,1),15),'SampleTime',num2str(dt),'Position',[40 110 80 170]);
gaitInit = [ones(4,1); zeros(12,1)];
add_block('simulink/Discrete/Unit Delay',[modelName '/gait info delay'], ...
    'InitialCondition',mat2str(gaitInit,15),'SampleTime',num2str(dt),'Position',[40 220 80 260]);

% Estimator: [estState(486); meas(46); gaitInfo(16)] -> 486.
add_block('simulink/Signal Routing/Mux',[modelName '/estimator input mux'],'Inputs','3','Position',[210 240 230 350]);
addInterpreted(modelName,'Walking Estimator','slWalkingGaitEstimatorVector',486,[290 240 380 350],dt);

% Controller: [ctrlState(232); estVec(486); meas(46); walkingScenario(48)] -> 312.
add_block('simulink/Signal Routing/Mux',[modelName '/controller input mux'],'Inputs','4','Position',[210 390 230 560]);
addInterpreted(modelName,'Walking Controller','slWalkingControllerVector',312,[290 390 380 560],dt);
add_block('simulink/Signal Routing/Demux',[modelName '/controller output demux'], ...
    'Outputs','[232 16 16 48]','Position',[450 420 470 540]);

add_line(modelName,'3d multibody plant/1','measurement source mux/1','autorouting','on');
add_line(modelName,'time/1','measurement source mux/2','autorouting','on');
add_line(modelName,'measurement scenario vector/1','measurement source mux/3','autorouting','on');
add_line(modelName,'measurement source mux/1','multibody measurement conversion/1','autorouting','on');

add_line(modelName,'estimator state delay/1','estimator input mux/1','autorouting','on');
add_line(modelName,'multibody measurement conversion/1','estimator input mux/2','autorouting','on');
add_line(modelName,'gait info delay/1','estimator input mux/3','autorouting','on');
add_line(modelName,'estimator input mux/1','Walking Estimator/1','autorouting','on');
add_line(modelName,'Walking Estimator/1','estimator state delay/1','autorouting','on');

add_line(modelName,'controller state delay/1','controller input mux/1','autorouting','on');
add_line(modelName,'Walking Estimator/1','controller input mux/2','autorouting','on');
add_line(modelName,'multibody measurement conversion/1','controller input mux/3','autorouting','on');
add_line(modelName,'walking scenario vector/1','controller input mux/4','autorouting','on');
add_line(modelName,'controller input mux/1','Walking Controller/1','autorouting','on');
add_line(modelName,'Walking Controller/1','controller output demux/1','autorouting','on');
add_line(modelName,'controller output demux/1','controller state delay/1','autorouting','on');
add_line(modelName,'controller output demux/2','torque command delay/1','autorouting','on');
add_line(modelName,'controller output demux/3','gait info delay/1','autorouting','on');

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
add_block('simulink/Sinks/Out1',[modelName '/ctrl_out'],'Position',[520 470 550 490]);
% The plant outputs run at the solver microstep rate (order 100 kHz on
% contact-heavy phases), which serializes to gigabytes per run and
% exhausts parsim worker memory. Evaluation needs only a fraction of that:
% both evaluation-only outputs are rate-transitioned to 200 Hz here.
logDt = 0.005;
add_block('simulink/Signal Attributes/Rate Transition',[modelName '/sens log rate'],'OutPortSampleTime',num2str(logDt),'Position',[760 165 795 195]);
add_block('simulink/Signal Attributes/Rate Transition',[modelName '/z log rate'],'OutPortSampleTime',num2str(logDt),'Position',[760 225 795 255]);
add_line(modelName,'multibody measurement conversion/1','measurement/1','autorouting','on');
add_line(modelName,'3d multibody plant/1','sens log rate/1','autorouting','on');
add_line(modelName,'3d multibody plant/2','z log rate/1','autorouting','on');
add_line(modelName,'sens log rate/1','sens/1','autorouting','on');
add_line(modelName,'z log rate/1','z/1','autorouting','on');
add_line(modelName,'Walking Estimator/1','est_state/1','autorouting','on');
add_line(modelName,'Walking Controller/1','ctrl_out/1','autorouting','on');
ann=Simulink.Annotation(modelName,['Truth z is evaluation-only. The walking estimator and the walking ' ...
    'integration controller receive only the packed estimator-interface measurement vector. ' ...
    'Planner 100 Hz / force allocation 500 Hz / MIT torque 1 kHz multi-rate loop of issue #53.']);
ann.Position=[250 20 760 65];
save_system(modelName,modelPath);
fprintf('Walking closed-loop harness written: %s\n',modelPath);
end

function block = addInterpreted(modelName, name, functionName, outputWidth, position, dt)
block = add_block('simulink/User-Defined Functions/Interpreted MATLAB Function',[modelName '/' name], ...
    'MATLABFcn',functionName,'OutputDimensions',num2str(outputWidth),'SampleTime',num2str(dt),'Position',position);
end
