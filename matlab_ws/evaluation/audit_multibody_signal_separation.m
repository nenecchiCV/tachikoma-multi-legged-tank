function report = audit_multibody_signal_separation(rootDir, modelName)
%AUDIT_MULTIBODY_SIGNAL_SEPARATION Audit evaluation-only truth fanout.
%   The multibody harness exposes sens for sensor conversion and z for truth.
%   This audit verifies that z leaves the plant model reference only toward
%   the root z logging port. The sens-to-measurement conversion is responsible
%   for selecting physical sensor channels; estimator/controller sources are
%   additionally checked for forbidden truth references.

if nargin < 1
    rootDir = fileparts(fileparts(mfilename('fullpath')));
end
if nargin < 2 || isempty(modelName)
    modelName = 'tachikoma_multibody_closed_loop';
end
addpath(fullfile(rootDir, 'simulink'));
addpath(fullfile(rootDir, 'plant', 'multibody'));
violations = strings(0, 1);
controllerSource = fileread(fullfile(rootDir, 'control', 'updateFrameController.m'));
estimatorSource = fileread(fullfile(rootDir, 'estimation', 'updateFrameEstimator.m'));
for token = ["result.truth", "framePlantDeriv", "truthBus", "wallContactForce"]
    if contains(controllerSource, token)
        violations(end+1) = "controller source contains " + token; %#ok<AGROW>
    end
    if contains(estimatorSource, token)
        violations(end+1) = "estimator source contains " + token; %#ok<AGROW>
    end
end

modelPath = fullfile(rootDir, 'simulink', [modelName '.slx']);
if ~isfile(modelPath)
    build_tachikoma_multibody_closed_loop(modelName);
end
if ~bdIsLoaded(modelName)
    load_system(modelPath);
end
plantBlock = [modelName '/planar multibody plant'];
pc = get_param(plantBlock, 'PortConnectivity');
if numel(pc) < 3
    violations(end+1) = "plant model reference ports are incomplete";
else
    % PortConnectivity includes input ports followed by output ports. The
    % model has one input and two outputs, so index 3 is output z.
    zPort = pc(3);
    for k = 1:numel(zPort.DstBlock)
        dst = zPort.DstBlock(k);
        if dst > 0
            dstName = string(get_param(dst, 'Name'));
            if dstName ~= "z"
                violations(end+1) = "truth z connects to " + dstName; %#ok<AGROW>
            end
        end
    end
end
report = struct('model', string(modelName), 'violations', violations, ...
    'passed', isempty(violations), ...
    'auditTargets', ["controller", "estimator", "multibody truth z fanout"]);
end
