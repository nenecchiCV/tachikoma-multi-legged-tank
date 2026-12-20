function common = normalize_multibody_step_result(result, modelName)
%NORMALIZE_MULTIBODY_STEP_RESULT Adapt multibody harness output to regression schema.

if nargin < 2 || isempty(modelName)
    modelName = "planar-multibody";
end
if isfield(result, 'commonSignalVersion')
    common = result;
    return;
end
raw = result.sensRaw;
time = result.time(:).';
N = numel(time);
p = tachikomaFrameParams();
cp = tachikomaControllerParams();

% Build a planar state-like truth array in the Stage-1 layout used by the
% evaluator. Foot positions are wheel centers; the evaluator compares them
% against terrain height, so subtract the radius for contact-point height.
X = zeros(20, N);
X(1,:) = raw(1,:);       % x
X(2,:) = raw(3,:) - p.footRadius; % hip/body reference height above contact point
X(3,:) = raw(5,:);       % pitch
X(4,:) = raw(2,:);
X(5,:) = raw(4,:);
X(6,:) = raw(6,:);
X(7,:) = raw(17,:);
X(8,:) = raw(18,:) - p.footRadius;
X(9,:) = raw(19,:);
X(10,:) = raw(20,:);
X(11,:) = raw(21,:);
X(12,:) = raw(22,:) - p.footRadius;
X(13,:) = raw(23,:);
X(14,:) = raw(24,:);

mode = squeeze(result.mode.Data).';
if numel(mode) ~= N
    mode = interp1(result.mode.Time(:).', mode, time, 'previous', 'extrap');
end
normalPair = zeros(2,N);
wallPair = zeros(2,N);
normalPair(1,:) = raw(26,:) + raw(29,:);
normalPair(2,:) = raw(32,:) + raw(35,:);
wallPair(1,:) = raw(28,:);
wallPair(2,:) = raw(34,:);
legPower = zeros(2,N);
legPower(1,:) = raw(43,:) + raw(45,:) + raw(47,:);
legPower(2,:) = raw(44,:) + raw(46,:) + raw(48,:);

if isfield(result, 'estState') && ~isempty(result.estState)
    estv = result.estState.Data;
    if size(estv,1) ~= 41 && size(estv,2) == 41, estv = estv.'; end
    estState = estv(1:6,:);
    if size(estState,2) ~= N
        estState = interp1(result.estState.Time(:).', estState.', time, 'linear', 'extrap').';
    end
else
    estState = X(1:6,:);
end
if isfield(result, 'uCmd') && ~isempty(result.uCmd)
    u = result.uCmd.Data.';
    if size(u,2) ~= N
        u = interp1(result.uCmd.Time(:).', u.', time, 'linear', 'extrap').';
    end
else
    u = zeros(6,N);
end

common = struct();
common.commonSignalVersion = 1;
common.modelName = string(modelName);
common.seed = result.seed;
common.time = time;
common.dt = median(diff(time));
common.params = p;
common.controllerParams = cp;
common.mode = mode;
common.estimated.state = estState;
common.estimated.legLen = zeros(2,N);
common.estimated.step = zeros(2,N);
common.estimated.contact = normalPair > p.contactThreshold;
common.truth.state = X;
common.truth.bodyPositionXZ = X(1:2,:);
common.truth.bodyPitch = X(3,:);
common.truth.bodyVelocityXZ = X(4:5,:);
common.truth.bodyPitchRate = X(6,:);
common.truth.footX = X([7,11],:);
common.truth.footZ = X([8,12],:);
common.truth.legLen = zeros(2,N);
common.truth.legPower = legPower;
common.truth.pLimit = zeros(2,N);
common.truth.bodyAcc = zeros(2,N);
common.command.raw = u;
common.command.legExtensionForce = u(1:2,:);
common.command.legHorizontalForce = u(3:4,:);
common.command.wheelForce = u(5:6,:);
common.contact.normalForce = normalPair;
common.contact.wallForce = wallPair;
common.measurement = result.measurement;
common.signalCount = N;
end
