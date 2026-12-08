function report = audit_signal_separation(rootDir, modelName)
%AUDIT_SIGNAL_SEPARATION Audit truth/measurement boundaries in code and Simulink.
if nargin < 1
    rootDir = fileparts(fileparts(mfilename('fullpath')));
end
if nargin < 2 || isempty(modelName)
    modelName = 'tachikoma_frame_closed_loop';
end
violations = strings(0, 1);
controllerSource = fileread(fullfile(rootDir, 'control', 'updateFrameController.m'));
estimatorSource = fileread(fullfile(rootDir, 'estimation', 'updateFrameEstimator.m'));
forbidden = ["result.truth", "framePlantDeriv", "normalForce", "wallForce"];
for token = forbidden
    if contains(controllerSource, token)
        violations(end+1) = "controller source contains " + token; %#ok<AGROW>
    end
    if contains(estimatorSource, token) && token ~= "normalForce"
        violations(end+1) = "estimator source contains " + token; %#ok<AGROW>
    end
end

modelPath = fullfile(rootDir, 'simulink', [modelName '.slx']);
if ~isfile(modelPath)
    build_tachikoma_frame_closed_loop(modelName);
end
if ~bdIsLoaded(modelName)
    load_system(modelPath);
end
truthBlock = [modelName '/x truth delay'];
truthHandle = getSimulinkBlockHandle(truthBlock);
if truthHandle < 0
    violations(end+1) = "truth delay block not found: " + string(truthBlock);
end
lines = find_system(modelName, 'FindAll', 'on', 'Type', 'Line');
allowedDest = {'plant input mux', 'sensor input mux', 'x_truth'};
for k = 1:numel(lines)
    src = get_param(lines(k), 'SrcBlockHandle');
    dst = get_param(lines(k), 'DstBlockHandle');
    if truthHandle > 0 && src == truthHandle
        for d = reshape(dst, 1, [])
            if d > 0
                dstName = get_param(d, 'Name');
                if ~ismember(dstName, allowedDest)
                    violations(end+1) = "truth delay connects directly to " + string(dstName); %#ok<AGROW>
                end
            end
        end
    end
end
report = struct('model', string(modelName), 'violations', violations, ...
    'passed', isempty(violations), ...
    'auditTargets', ["controller", "estimator", "Simulink truth fanout"]);
end
