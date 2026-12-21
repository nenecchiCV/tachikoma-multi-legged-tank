function report = audit_rl_signal_separation(rootDir, modelName)
%AUDIT_RL_SIGNAL_SEPARATION Audit truth/measurement boundaries for the RL harness.
%   Source audit: the observation construction, policy inference, safety
%   layer, controller, and walking estimator chain must not reference plant
%   truth or terrain truth. Model audit: the plant truth z fanout of the RL
%   harness must reach only the root z logging port. This extends
%   audit_3d_signal_separation to the issue-#49/#52 walking chain.

if nargin < 1
    rootDir = resolve_tachikoma_matlab_ws();
end
if nargin < 2 || isempty(modelName)
    modelName = 'tachikoma_rl_closed_loop';
end
violations = strings(0, 1);
files = [ ...
    string(fullfile(rootDir, 'rl', 'buildStandingObservation.m')), ...
    string(fullfile(rootDir, 'rl', 'inferStandingPolicyMLP.m')), ...
    string(fullfile(rootDir, 'rl', 'applyWalkingSafetyLayer.m')), ...
    string(fullfile(rootDir, 'rl', 'updateStandingRlController.m')), ...
    string(fullfile(rootDir, 'rl', 'initStandingRlController.m')), ...
    string(fullfile(rootDir, 'estimation', 'walking', 'updateWalkingEstimator.m')), ...
    string(fullfile(rootDir, 'estimation', 'walking', 'updateWalkingOdometerEKF.m')), ...
    string(fullfile(rootDir, 'estimation', 'walking', 'updateContactProbability.m')), ...
    string(fullfile(rootDir, 'estimation', 'walking', 'estimateLocalTerrainPlane.m'))];
for k = 1:numel(files)
    if ~isfile(char(files(k)))
        violations(end+1) = "missing source file " + string(files(k)); %#ok<AGROW>
        continue;
    end
    source = fileread(char(files(k)));
    for token = ["result.truth", "truthBus", "plantTruth", "bodyPositionTruth", ...
            "contactNormalForceTruth", "sensRaw", "sampleTachikomaTerrainHeight", ...
            "generateTachikomaTerrain", "truthHeightAtCells"]
        if contains(source, token)
            violations(end+1) = string(files(k)) + " contains forbidden truth token " + token; %#ok<AGROW>
        end
    end
end

modelPath = fullfile(rootDir, 'simulink', [modelName '.slx']);
truthSinks = 0;
if ~isfile(modelPath)
    violations(end+1) = "missing harness model " + string(modelPath);
else
    loadedHere = false;
    if ~bdIsLoaded(modelName)
        load_system(modelPath);
        loadedHere = true;
    end
    plantBlock = [modelName '/3d multibody plant'];
    pc = get_param(plantBlock, 'PortConnectivity');
    if numel(pc) < 2
        violations(end+1) = "harness plant model reference ports are incomplete";
    else
        truthPort = pc(2);
        dests = truthPort.DstBlock;
        % The truth vector may feed the sensor-model input mux of the
        % measurement conversion chain (the conversion synthesizes the
        % realistic sensor vector from truth — it IS the sensor model), but
        % never the estimator or controller blocks.
        sensorModelBlocks = "measurement source mux";
        for k = 1:numel(dests)
            if dests(k) < 0
                continue;
            end
            blockType = get_param(dests(k), 'BlockType');
            blockName = string(get_param(dests(k), 'Name'));
            if strcmp(blockType, 'Outport')
                truthSinks = truthSinks + 1;
            elseif any(blockName == sensorModelBlocks)
                % verify the mux fanout reaches only the measurement conversion
                muxPc = get_param(dests(k), 'PortConnectivity');
                muxDst = muxPc(end).DstBlock;
                for j = 1:numel(muxDst)
                    if muxDst(j) < 0
                        continue;
                    end
                    dstName = string(get_param(muxDst(j), 'Name'));
                    if ~contains(dstName, 'measurement conversion')
                        violations(end+1) = "sensor-model mux drives non-conversion block " + dstName; %#ok<AGROW>
                    end
                end
            else
                violations(end+1) = "plant truth z drives non-logging block " + blockName; %#ok<AGROW>
            end
        end
        if truthSinks == 0
            violations(end+1) = "plant truth z is not logged; evaluation boundary broken";
        end
    end
end

report = struct();
report.violations = violations;
report.pass = isempty(violations);
report.modelName = modelName;
if report.pass
    fprintf('RL signal separation audit: PASS (truth z reaches only the logging port)\n');
else
    fprintf('RL signal separation audit: FAIL (%d violations)\n', numel(violations));
    for k = 1:numel(violations)
        fprintf('  %s\n', violations(k));
    end
end
end
