function outputFile = export_multibody_explorer_video(seed, outputFile, tEnd, playbackSpeed)
%EXPORT_MULTIBODY_EXPLORER_VIDEO Export a Multibody Explorer replay video.
%   The closed-loop harness references the Simscape plant through a Model
%   block, and Simscape Multibody does not visualize referenced models. This
%   function therefore creates a temporary copy of the harness in which the
%   referenced plant is expanded into a subsystem, simulates that copy, and
%   records the result with smwritevideo. Run it in a desktop MATLAB session;
%   batch MATLAB does not provide the interactive Multibody Explorer window.
%   smwritevideo finalizes MPEG-4 output asynchronously after MATLAB returns
%   to idle, so this function returns the output path after starting the write
%   and uses a timer to report the validated duration/frame count. The
%   temporary model is created under tmp/ and is not a production model.

if nargin < 1 || isempty(seed)
    seed = 4;
end
if nargin < 2 || isempty(outputFile)
    outputFile = 'docs/plan/assets/stage3_g2_seed4_multibody_explorer.mp4';
end
if nargin < 3 || isempty(tEnd)
    tEnd = 5.5;
end
if nargin < 4 || isempty(playbackSpeed)
    playbackSpeed = 1.5;
end

matlabWsDir = fileparts(fileparts(mfilename('fullpath')));
rootDir = fileparts(matlabWsDir);
if ~isempty(outputFile) && isempty(regexp(outputFile, '^([A-Za-z]:[/\]|/|\\)', 'once'))
    outputFile = fullfile(rootDir, outputFile);
end
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','evaluation','simulink'}
    addpath(fullfile(matlabWsDir, rel{1}));
end
defineTachikomaBuses();

sourceModel = 'tachikoma_multibody_closed_loop';
plantName = 'tachikoma_planar_multibody';
visualModel = 'tachikoma_multibody_explorer_replay';
visualDir = fullfile(rootDir, 'tmp');
if ~isfolder(visualDir)
    mkdir(visualDir);
end
visualFile = fullfile(visualDir, [visualModel '.slx']);
if bdIsLoaded(visualModel)
    close_system(visualModel, 0);
end
copyfile(fullfile(matlabWsDir, 'simulink', [sourceModel '.slx']), visualFile, 'f');
load_system(visualFile);
load_system(plantName);
replaceModelReferenceWithSubsystem(visualModel, plantName);
% The harness itself has no Simscape configuration component because its plant
% is a referenced model. Copy the plant configuration before saving so the
% flattened copy owns the Multibody Explorer settings used below.
plantConfig = getActiveConfigSet(plantName);
visualConfig = attachConfigSetCopy(visualModel, plantConfig, true);
setActiveConfigSet(visualModel, get_param(visualConfig, 'Name'));
save_system(visualModel, visualFile);
close_system(visualModel, 0);

open_system(visualFile);
set_param(visualModel, 'SimMechanicsOpenEditorOnUpdate', 'on');
set_param(visualModel, 'InternalSimMechanicsExplorerSettings', jumpViewExplorerSettings());
set_param(visualModel, 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
    'MaxStep', '5e-4', 'RelTol', '1e-5');
set_param(visualModel, 'StopTime', num2str(tEnd, 15));
rng(seed);
sim(visualModel);
drawnow;
pause(2);

[outDir, outName] = fileparts(outputFile);
if isempty(outDir)
    outDir = '.';
end
if ~isfolder(outDir)
    mkdir(outDir);
end
videoBase = fullfile(outDir, outName);
if isfile([videoBase '.mp4'])
    delete([videoBase '.mp4']);
end
smwritevideo(visualModel, videoBase, ...
    'PlaybackSpeedRatio', playbackSpeed, ...
    'FrameRate', 15, ...
    'VideoFormat', 'mpeg-4', ...
    'FrameSize', [800 452]);

videoFile = [videoBase '.mp4'];
scheduleVideoCompletionMonitor(videoFile, 120);
fprintf('Multibody Explorer video export started: %s\n', videoFile);
fprintf('MPEG-4 finalization is asynchronous; completion is reported when readable.\n');
outputFile = videoFile;
end

function replaceModelReferenceWithSubsystem(modelName, plantName)
plantBlock = [modelName '/planar multibody plant'];
position = get_param(plantBlock, 'Position');
lineHandles = get_param(plantBlock, 'LineHandles');
fields = fieldnames(lineHandles);
for f = 1:numel(fields)
    handles = lineHandles.(fields{f});
    for k = 1:numel(handles)
        if handles(k) > 0
            delete_line(handles(k));
        end
    end
end
delete_block(plantBlock);
subsystem = add_block('built-in/Subsystem', plantBlock, 'Position', position);
Simulink.BlockDiagram.copyContentsToSubsystem(plantName, subsystem);
add_line(modelName, 'command bus creator/1', 'planar multibody plant/1', 'autorouting', 'on');
add_line(modelName, 'planar multibody plant/1', 'measurement source mux/1', 'autorouting', 'on');
add_line(modelName, 'planar multibody plant/1', 'torque conversion mux/2', 'autorouting', 'on');
add_line(modelName, 'planar multibody plant/1', 'sens/1', 'autorouting', 'on');
add_line(modelName, 'planar multibody plant/2', 'z/1', 'autorouting', 'on');
end

function settings = jumpViewExplorerSettings()
%JUMPVIEWEXPLORERSETTINGS Orthographic Y-up/front camera focused on the step.
%   Multibody Explorer stores its view as XML in the hidden model parameter
%   InternalSimMechanicsExplorerSettings. The planar model uses x forward and
%   y upward; planar_xy therefore gives the intended side view. The camera
%   spans approximately 3.2 x 1.8 m around the 3.0 m step so that approach,
%   liftoff, wall clearance, and landing remain visible without making the
%   robot unnecessarily small.
settings = [ ...
    '<ExplorerConfiguration>' ...
    '<canonicalview>planar_xy</canonicalview>' ...
    '<TilePanel><TileInfo>' ...
    '<Tiles Columns="1" Count="1" Height="986" Rows="1" Width="1142">' ...
    '<Row Weight="1"/><Column Weight="1"/>' ...
    '<Tile Height="1" Width="1" X="0" Y="0"/>' ...
    '</Tiles></TileInfo>' ...
    '<SceneInfo><SceneViewer>' ...
    '<IsThisViewStd><IsStandardView>off</IsStandardView><StandardViewName>Front</StandardViewName></IsThisViewStd>' ...
    '<BGColor><R>1</R><G>1</G><B>1</B><A>1</A></BGColor>' ...
    '<Camera><DoPerspective>off</DoPerspective>' ...
    '<Position><X>3.0</X><Y>0.35</Y><Z>27.232962191506644</Z></Position>' ...
    '<Center><X>3.0</X><Y>0.35</Y><Z>0</Z></Center>' ...
    '<Up><X>0</X><Y>1</Y><Z>0</Z></Up>' ...
    '<XLim>1.6</XLim><YLim>0.9</YLim><ViewLimDist>0.01</ViewLimDist>' ...
    '</Camera></SceneViewer></SceneInfo>' ...
    '</TilePanel>' ...
    '<MechEditorPanel><GfxPanelCameraMap/><Cameras/>' ...
    '<VideoCreator><IncludeTiles>All</IncludeTiles><IncludeTime>on</IncludeTime>' ...
    '<IncludeWorldFrame>off</IncludeWorldFrame><PlaybackSpeedRatio>1</PlaybackSpeedRatio>' ...
    '<FrameRate>30</FrameRate><FrameSize>auto</FrameSize><VideoFormat>UncompressedAVI</VideoFormat>' ...
    '</VideoCreator></MechEditorPanel>' ...
    '<PlaybackSettings><PlaybackSpeedFactor>1</PlaybackSpeedFactor></PlaybackSettings>' ...
    '</ExplorerConfiguration>'];
end

function scheduleVideoCompletionMonitor(videoFile, timeoutSeconds)
%SCHEDULEVIDEOCOMPLETIONMONITOR Report video validity after MATLAB is idle.
%   Keeping a reference in root application data is necessary because a timer
%   referenced only by a local variable is garbage-collected when this function
%   returns. One export at a time is expected because the same visual model is
%   reused.
monitorKey = 'multibodyExplorerVideoCompletionMonitor';
if isappdata(0, monitorKey)
    oldTimer = getappdata(0, monitorKey);
    if isa(oldTimer, 'timer') && isvalid(oldTimer)
        if strcmp(oldTimer.Running, 'on')
            stop(oldTimer);
        end
        delete(oldTimer);
    end
    rmappdata(0, monitorKey);
end
monitor = timer('ExecutionMode', 'fixedSpacing', 'Period', 1.0, ...
    'BusyMode', 'drop', 'TimerFcn', @videoCompletionMonitor);
monitor.UserData = struct('videoFile', videoFile, ...
    'startTime', tic, 'timeoutSeconds', timeoutSeconds);
setappdata(0, monitorKey, monitor);
start(monitor);
end

function videoCompletionMonitor(monitor, ~)
data = monitor.UserData;
if isfile(data.videoFile)
    try
        reader = VideoReader(data.videoFile);
        fprintf('Multibody Explorer video written: %s (%.2f s, %d frames)\n', ...
            data.videoFile, reader.Duration, reader.NumFrames);
        cleanupVideoCompletionMonitor(monitor);
        return;
    catch
        % The explorer has not finalized the MPEG-4 stream yet.
    end
end
if toc(data.startTime) >= data.timeoutSeconds
    warning('export_multibody_explorer_video:videoNotFinalized', ...
        'Multibody Explorer video was not readable within %.0f s: %s', ...
        data.timeoutSeconds, data.videoFile);
    cleanupVideoCompletionMonitor(monitor);
end
end

function cleanupVideoCompletionMonitor(monitor)
monitorKey = 'multibodyExplorerVideoCompletionMonitor';
if strcmp(monitor.Running, 'on')
    stop(monitor);
end
if isappdata(0, monitorKey)
    rmappdata(0, monitorKey);
end
delete(monitor);
end
