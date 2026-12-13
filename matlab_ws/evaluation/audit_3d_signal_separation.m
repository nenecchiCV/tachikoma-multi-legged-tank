function report = audit_3d_signal_separation(rootDir)
%AUDIT_3D_SIGNAL_SEPARATION Audit truth/measurement boundaries for Stage-4 code.
%   The 3-D estimator and 4-leg controller are unit-tested before the closed
%   loop exists. This source audit therefore checks the algorithm boundary
%   directly; the future closed-loop harness must additionally audit truth
%   fanout at the model boundary.

if nargin < 1
    rootDir = fileparts(fileparts(mfilename('fullpath')));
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
            "wallContactForceTruth", "footContactForceTruth"]
        if contains(source, token)
            violations(end+1) = string(files(k)) + " contains forbidden truth token " + token; %#ok<AGROW>
        end
    end
end
report = struct('violations', violations, 'passed', isempty(violations), ...
    'auditTargets', ["3D estimator", "4-leg controller", "force distribution", "torque conversion"]);
end
