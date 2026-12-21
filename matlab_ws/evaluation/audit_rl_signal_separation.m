function report = audit_rl_signal_separation(rootDir, modelName)
%AUDIT_RL_SIGNAL_SEPARATION Audit truth/measurement boundaries for the RL harness.
%   Source audit: the observation construction, policy inference, safety
%   layer, controller, and walking estimator chain must not reference plant
%   truth or terrain truth. Model audit: the raw sens output may reach only
%   the sensor-model mux and its logging port, and the plant truth z may
%   reach only the root z logging port. This extends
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
    string(fullfile(rootDir, 'simulink', 'slStandingRlControllerVector.m')), ...
    string(fullfile(rootDir, 'simulink', 'slWalkingEstimatorVector.m')), ...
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
if ~isfile(modelPath)
    violations(end+1) = "missing harness model " + string(modelPath);
else
    if ~bdIsLoaded(modelName)
        load_system(modelPath);
    end
    pc = get_param([modelName '/3d multibody plant'], 'PortConnectivity');
    if numel(pc) < 3
        violations(end+1) = "harness plant model reference ports are incomplete";
    else
        % PortConnectivity lists input ports first. The plant has one input
        % and two outputs, so index 2 is sens and index 3 is truth z.
        muxName = "measurement source mux";
        sensNames = destinationNames(pc(2));
        for name = setdiff(sensNames, [muxName, "sens"])
            violations(end+1) = "raw sens drives " + name; %#ok<AGROW>
        end
        if any(sensNames == muxName)
            muxPc = get_param([modelName '/' char(muxName)], 'PortConnectivity');
            for name = setdiff(destinationNames(muxPc(end)), "multibody measurement conversion")
                violations(end+1) = "sensor-model mux drives " + name; %#ok<AGROW>
            end
        end
        zNames = destinationNames(pc(3));
        for name = setdiff(zNames, "z")
            violations(end+1) = "plant truth z drives " + name; %#ok<AGROW>
        end
        if ~any(zNames == "z")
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

function names = destinationNames(port)
%DESTINATIONNAMES Row vector of the block names driven by an output port.
names = strings(1, 0);
for k = 1:numel(port.DstBlock)
    if port.DstBlock(k) > 0
        names(end+1) = string(get_param(port.DstBlock(k), 'Name')); %#ok<AGROW>
    end
end
end
