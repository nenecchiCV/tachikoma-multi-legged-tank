function exportTachikomaCrossSimReferences(outputDir)
%EXPORTTACHIKOMACROSSSIMREFERENCES Export Simscape references for Isaac validation.
%   The static-support and zero-torque freefall traces are generated from the
%   independent 3-D multibody plant. CSV files are written in the public robot
%   coordinate convention x-forward/y-left/z-up.

if nargin < 1 || isempty(outputDir)
    rootDir = fileparts(fileparts(mfilename('fullpath')));
    outputDir = fullfile(fileparts(rootDir), 'rl_ws', 'assets', 'validation');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

modelName = 'tachikoma_crosssim_reference';
libraryName = 'tachikoma_crosssim_leg_library';
buildDir = fullfile(tempdir, 'tachikoma_crosssim_reference_build');
if ~isfolder(buildDir)
    mkdir(buildDir);
end
modelPath = build_tachikoma_3d_multibody(modelName, buildDir, libraryName);
load_system(modelPath);
cleanup = onCleanup(@() closeCrossSimModels(modelName, libraryName));

staticResult = run_tachikoma_3d_open_loop(modelName, 'static', 0.5);
freefallResult = run_tachikoma_3d_open_loop(modelName, 'freefall', 0.3);
staticTorque = tachikoma3DStaticTorqueCommand();

writeStateTrace(staticResult, fullfile(outputDir, 'static_support_reference.csv'), true);
writeStateTrace(freefallResult, fullfile(outputDir, 'freefall_reference.csv'), false);
writeStaticTorque(staticTorque, fullfile(outputDir, 'static_support_torque_command.csv'));

metadata = struct();
metadata.generatedBy = 'exportTachikomaCrossSimReferences';
metadata.coordinateConvention = 'x-forward/y-left/z-up';
metadata.staticCase = staticResult.caseName;
metadata.freefallCase = freefallResult.caseName;
metadata.freefallInitialHeight = 1.0;
metadata.staticInitialHeight = 0.34;
metadata.frameMass = tachikomaSkeletonParams().massFrame;
metadata.staticTorqueCommand = staticTorque;
save(fullfile(outputDir, 'crosssim_reference_metadata.mat'), 'metadata', 'staticTorque');
fid = fopen(fullfile(outputDir, 'crosssim_reference_metadata.json'), 'w');
if fid < 0
    error('exportTachikomaCrossSimReferences:openFailed', 'Could not write metadata JSON.');
end
jsonCleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid, '%s\n', jsonencode(rmfield(metadata, 'staticTorqueCommand'), PrettyPrint=true));
fprintf('Cross-simulator references written: %s\n', outputDir);
end

function writeStateTrace(result, path, includeActuator)
time = result.time(:);
pos = squeezeTimeseries3(result.truth.bodyPosition.Data);
vel = squeezeTimeseries3(result.truth.bodyLinearVelocity.Data);
quat = squeezeTimeseries4(result.truth.bodyOrientationQuat.Data);
data = [time, pos.', vel.', quat.'];
names = {'time','body_x','body_y','body_z','body_vx','body_vy','body_vz','quat_w','quat_x','quat_y','quat_z'};
if includeActuator
    act = result.truth.actuatorTorque.Data;
    n = size(act, 3);
    actLegMajor = zeros(n, 16);
    for k = 1:n
        one = act(:, :, k);
        actLegMajor(k, :) = reshape(one.', 1, 16);
    end
    torqueNames = cell(1, 16);
    for leg = 1:4
        for joint = 1:4
            torqueNames{(leg - 1) * 4 + joint} = sprintf('leg%d_tau%d', leg, joint);
        end
    end
    data = [data, actLegMajor];
    names = [names, torqueNames];
end
sampleTime = (time(1):0.005:time(end)).';
if isempty(sampleTime) || abs(sampleTime(end) - time(end)) > 1e-12
    sampleTime = [sampleTime; time(end)]; %#ok<AGROW>
end
sampled = interp1(time, data(:, 2:end), sampleTime, 'linear');
data = [sampleTime, sampled];
tbl = array2table(data, 'VariableNames', names);
writetable(tbl, path);
end

function values = squeezeTimeseries3(data)
values = squeeze(data);
if size(values, 1) ~= 3
    values = values.';
end
if size(values, 1) ~= 3
    error('squeezeTimeseries3:shape', 'Expected a 3-row time series.');
end
end

function values = squeezeTimeseries4(data)
values = squeeze(data);
if size(values, 1) ~= 4
    values = values.';
end
if size(values, 1) ~= 4
    error('squeezeTimeseries4:shape', 'Expected a 4-row time series.');
end
end

function writeStaticTorque(staticTorque, path)
tbl = table((1:4).', staticTorque.hipRoll, staticTorque.hipPitch, staticTorque.knee, staticTorque.wheel, ...
    'VariableNames', {'leg','hip_roll_torque','hip_pitch_torque','knee_torque','wheel_torque'});
writetable(tbl, path);
end

function closeCrossSimModels(modelName, libraryName)
for name = [string(modelName), string(libraryName)]
    if bdIsLoaded(char(name))
        close_system(char(name), 0);
    end
end
end
