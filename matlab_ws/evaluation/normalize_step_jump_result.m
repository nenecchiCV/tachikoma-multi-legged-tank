function common = normalize_step_jump_result(result, modelName)
%NORMALIZE_STEP_JUMP_RESULT Normalize planar MIL logs to the common result schema.
%   The schema is the regression boundary for planar MIL, planar multibody,
%   and future 4-leg 3-D multibody adapters.

if nargin < 2 || isempty(modelName)
    if isfield(result, 'modelName')
        modelName = result.modelName;
    else
        modelName = "planar-mil";
    end
end
if isfield(result, 'commonSignalVersion')
    common = result;
    return;
end
X = result.truth.state;
N = numel(result.time);
common = struct();
common.commonSignalVersion = 1;
common.modelName = string(modelName);
common.seed = result.seed;
common.time = result.time(:).';
common.dt = result.dt;
common.params = result.params;
common.controllerParams = result.controllerParams;
common.mode = result.truth.mode;
common.estimated.state = result.estimated.state;
common.estimated.legLen = result.estimated.legLen;
common.estimated.step = result.estimated.step;
common.estimated.contact = result.estimated.contact;
common.truth.state = X;
common.truth.bodyPositionXZ = X(1:2, :);
common.truth.bodyPitch = X(3, :);
common.truth.bodyVelocityXZ = X(4:5, :);
common.truth.bodyPitchRate = X(6, :);
common.truth.footX = X([7, 11], :);
common.truth.footZ = X([8, 12], :);
common.truth.legLen = result.truth.legLen;
common.truth.legPower = result.truth.legPower;
common.truth.pLimit = result.truth.pLimit;
common.truth.bodyAcc = result.truth.bodyAcc;
common.command.raw = result.truth.input;
common.command.legExtensionForce = result.truth.input(1:2, :);
common.command.legHorizontalForce = result.truth.input(3:4, :);
common.command.wheelForce = result.truth.input(5:6, :);
common.contact.normalForce = result.truth.normalForce;
common.contact.wallForce = result.truth.wallForce;
common.measurement = result.measurement;
common.signalCount = N;
end
