function report = audit_3d_signal_separation(rootDir, modelName)
%AUDIT_3D_SIGNAL_SEPARATION Audit truth/measurement boundaries for Stage-4/5 code.
%   The source audit checks the algorithm boundary directly: neither the 3-D
%   estimator nor the 4-leg controller chain may reference plant truth. When
%   the closed-loop harness exists, the model audit additionally verifies
%   that the plant truth z fanout reaches only the root z logging port, and
%   that the estimator/controller blocks are driven by the measurement and
%   feedback paths rather than the plant truth port.

if nargin < 1
    rootDir = resolve_tachikoma_matlab_ws();
end
if nargin < 2 || isempty(modelName)
    modelName = 'tachikoma_3d_mb_closed_loop';
end
violations = strings(0, 1);
files = [ ...
    string(fullfile(rootDir, 'estimation', 'updateFrameEstimator3D.m')), ...
    string(fullfile(rootDir, 'control', 'updateFrameController4Leg.m')), ...
    string(fullfile(rootDir, 'control', 'distributePairCommand4Leg.m')), ...
    string(fullfile(rootDir, 'control', 'fourLegForceCommandToJointBus.m'))];
for k = 1:numel(files)
    if ~isfile(char(files(k)))
        violations(end+1) = "missing Stage-4 source file " + string(files(k)); %#ok<AGROW>
        continue;
    end
    source = fileread(char(files(k)));
    for token = ["result.truth", "truthBus", "plantTruth", "bodyPositionTruth", ...
            "contactNormalForce", "contactTangentForce", "wallContactForce", ...
            "wallContactForceTruth", "footContactForceTruth", ...
            "sampleTachikomaTerrainHeight", "generateTachikomaTerrain", "truthHeightAtCells"]
        if contains(source, token)
            violations(end+1) = string(files(k)) + " contains forbidden truth token " + token; %#ok<AGROW>
        end
    end
end

measurementFile = fullfile(rootDir, 'plant', 'multibody', 'multibody3DMeasurement.m');
if ~isfile(measurementFile)
    violations(end+1) = "missing 3D measurement conversion file " + string(measurementFile);
else
    measurementSource = fileread(measurementFile);
    compactSource = regexprep(measurementSource, '\s+', '');
    for token = ["lowerF", "stepF", "contactTangentForce", "wallContactForce", ...
            "base+19", "base+20", "base+21", "base+22", "base+23", "base+24"]
        if contains(compactSource, token)
            violations(end+1) = "3D measurement conversion contains tangential/contact-truth token " + token; %#ok<AGROW>
        end
    end
end

modelPath = fullfile(rootDir, 'simulink', [modelName '.slx']);
if isfile(modelPath)
    if ~bdIsLoaded(modelName)
        load_system(modelPath);
    end
    plantBlock = [modelName '/3d multibody plant'];
    pc = get_param(plantBlock, 'PortConnectivity');
    if numel(pc) < 3
        violations(end+1) = "3D plant model reference ports are incomplete";
    else
        % PortConnectivity lists input ports first. The plant has one input
        % and two outputs, so index 2 is sens and index 3 is output z.
        sensPort = pc(2);
        for k = 1:numel(sensPort.DstBlock)
            dst = sensPort.DstBlock(k);
            if dst > 0
                dstName = string(get_param(dst, 'Name'));
                if dstName ~= "measurement source mux" && dstName ~= "sens"
                    violations(end+1) = "raw sensor/truth sens connects to " + dstName; %#ok<AGROW>
                end
            end
        end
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
end
report = struct('model', string(modelName), 'violations', violations, ...
    'passed', isempty(violations), ...
    'auditTargets', ["3D estimator", "4-leg controller", "force distribution", ...
    "torque conversion", "3D truth z fanout", "height-map truth-to-sensor path", ...
    "foot contact-force truth isolation"]);
end
