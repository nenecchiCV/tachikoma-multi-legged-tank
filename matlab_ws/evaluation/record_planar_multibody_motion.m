function files = record_planar_multibody_motion(modelName, outputDir)
%RECORD_PLANAR_MULTIBODY_MOTION Record representative motions via Mechanics Explorer.
%   FILES = RECORD_PLANAR_MULTIBODY_MOTION(MODELNAME, OUTPUTDIR) rebuilds the
%   planar multibody plant, simulates the three representative cases
%   "static" (nominal support), "extension" (maximum-torque jump), and
%   "drop" (released support followed by recovery), and writes one MPEG-4
%   video per case into OUTPUTDIR using smwritevideo. Mechanics Explorer
%   visualization must be enabled for the model.
%
%   Example:
%       files = record_planar_multibody_motion('tachikoma_planar_multibody_rec');

if nargin < 1 || isempty(modelName)
    modelName = 'tachikoma_planar_multibody_rec';
end
if nargin < 2 || isempty(outputDir)
    rootDir = fileparts(fileparts(mfilename('fullpath')));
    outputDir = fullfile(rootDir, 'results', 'mechanics_explorer');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

tmpDir = tempdir;
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
modelPath = build_tachikoma_planar_multibody(modelName, tmpDir);
load_system(modelPath);
set_param(modelName, 'SimMechanicsOpenEditorOnUpdate', 'on');

skeleton = tachikomaSkeletonParams();
l = skeleton.geometry.thighLength;
alpha = acos(skeleton.geometry.legRadialNominal / (2 * l));

cases = {'static', 'extension', 'drop'};
files = cell(numel(cases), 1);
for k = 1:numel(cases)
    name = cases{k};
    inputData = caseInput(name, modelName, skeleton, l, alpha);
    simIn = Simulink.SimulationInput(modelName);
    simIn = simIn.setExternalInput(inputData);
    set_param(modelName, 'StopTime', num2str(caseStopTime(name), 15));
    sim(simIn);
    files{k} = fullfile(outputDir, sprintf('%s_%s.mp4', modelName, name));
    smwritevideo(modelName, files{k}, 'VideoFormat', 'mpeg-4', 'FrameRate', 30);
    fprintf('Wrote %s\n', files{k});
end
end

function tEnd = caseStopTime(name)
switch name
    case 'static'
        tEnd = 1.0;
    case 'extension'
        tEnd = 1.0;
    case 'drop'
        tEnd = 1.2;
    otherwise
        tEnd = 1.0;
end
end

function inputData = caseInput(name, modelName, skeleton, l, alpha)
tEnd = caseStopTime(name);
inputData = planarMultibodyStaticInput(modelName, tEnd);
switch name
    case 'extension'
        ts = [0, 0.05, tEnd].';
        hip = zeros(numel(ts), 4);
        knee = zeros(numel(ts), 4);
        for k = 1:numel(ts)
            cmdF = legCommandToJointTorque(1500, 0, 0, [alpha, -alpha], ...
                l, skeleton.geometry.wheelRadius, 2, 0.0, "world");
            cmdR = legCommandToJointTorque(1500, 0, 0, [-alpha, alpha], ...
                l, skeleton.geometry.wheelRadius, 2, 0.0, "world");
            hip(k,:) = [cmdF.hipPitchTorque(1), cmdF.hipPitchTorque(1), ...
                cmdR.hipPitchTorque(1), cmdR.hipPitchTorque(1)];
            knee(k,:) = [cmdF.kneeTorque(1), cmdF.kneeTorque(1), ...
                cmdR.kneeTorque(1), cmdR.kneeTorque(1)];
        end
        inputData{1}.hipPitchTorqueCmd = timeseries(permute(hip.', [1 3 2]), ts);
        inputData{1}.kneeTorqueCmd = timeseries(permute(knee.', [1 3 2]), ts);
    case 'drop'
        % Release support for 0.3 s so the body falls onto the wheels, then
        % restore the nominal support torques for the recovery phase.
        ts = [0, 0.10, 0.40, tEnd].';
        hold = inputData{1}.hipPitchTorqueCmd.Data(:, :, end);
        scale = [0; 0; 1; 1];
        inputData{1}.hipPitchTorqueCmd = timeseries( ...
            repmat(hold, 1, 1, numel(ts)) .* reshape(scale, 1, 1, []), ts);
        hold = inputData{1}.kneeTorqueCmd.Data(:, :, end);
        inputData{1}.kneeTorqueCmd = timeseries( ...
            repmat(hold, 1, 1, numel(ts)) .* reshape(scale, 1, 1, []), ts);
    case 'static'
        % Nominal support already loaded by planarMultibodyStaticInput.
    otherwise
        error('record_planar_multibody_motion:unknownCase', 'Unknown case %s.', name);
end
end
