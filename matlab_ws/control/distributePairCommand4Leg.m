function dist = distributePairCommand4Leg(u, est, cp, flightLenTarget, horizontalPlan)
%DISTRIBUTEPAIRCOMMAND4LEG Distribute front/rear pair commands to four legs.
%   Pair sums are conserved exactly. Roll feedback changes only the left/right
%   split of vertical force, while yaw feedback changes only the left/right
%   split of wheel traction. In FLIGHT the linear length controller is applied
%   to each physical leg; because the controller is linear and each leg uses
%   half the pair gain, the pair force sum is still conserved while a lagging
%   leg receives the larger corrective force.

if nargin < 4
    flightLenTarget = [];
end
if nargin < 5
    horizontalPlan = [];
end
if numel(u) ~= 6
    error('distributePairCommand4Leg:sizeMismatch', ...
        'u must be [frontP; rearP; frontT; rearT; frontFw; rearFw].');
end

pairP = u(1:2).';
pairT = u(3:4).';
pairFw = u(5:6).';
hipY = cp.hipY;

rollMoment = -cp.rollKp * est.roll - cp.rollKd * est.rollRate;
rollMoment = min(max(rollMoment, -cp.rollMomentMax), cp.rollMomentMax);
requiredDifference = rollMoment / max(hipY, 1e-6);
pairShare = [0.5, 0.5];
deltaP = pairShare .* requiredDifference;
for k = 1:2
    scale = max(abs(pairP(k)), 1e-6);
    deltaP(k) = min(max(deltaP(k), -cp.rollForceBiasMaxFrac * scale), ...
        cp.rollForceBiasMaxFrac * scale);
end

yawMoment = -cp.yawKp * est.yaw - cp.yawKd * est.yawRate;
yawMoment = min(max(yawMoment, -cp.yawMomentMax), cp.yawMomentMax);
requiredWheelDifference = yawMoment / max(hipY, 1e-6);
deltaFw = pairShare .* requiredWheelDifference;
deltaFw = min(max(deltaFw, -cp.yawForceBiasMax), cp.yawForceBiasMax);

lateralRollTotal = cp.rollLateralKp * est.roll + cp.rollLateralKd * est.rollRate;
lateralRollTotal = min(max(lateralRollTotal, -cp.rollLateralForceMax), cp.rollLateralForceMax);

P = zeros(4, 1);
T = zeros(4, 1);
L = zeros(4, 1);
Fw = zeros(4, 1);
rows = {[1, 2], [3, 4]};
flightLenTargetValue = [];
flightLenRateTarget = [0.0; 0.0];
if isstruct(flightLenTarget) && numel(flightLenTarget.target) == 2
    flightLenTargetValue = flightLenTarget.target(:);
    if isfield(flightLenTarget, 'rate') && numel(flightLenTarget.rate) == 2
        flightLenRateTarget = flightLenTarget.rate(:);
    end
elseif numel(flightLenTarget) == 2
    flightLenTargetValue = flightLenTarget(:);
end
usePerLegFlight = ~isempty(flightLenTargetValue) && any(isfinite(flightLenTargetValue));
usePerLegHorizontal = isstruct(horizontalPlan) && ...
    numel(horizontalPlan.target) == 2 && all(isfinite(horizontalPlan.target));
for k = 1:2
    idx = rows{k};
    % Left is the first element of each pair. Positive delta means left minus
    % right vertical force; positive wheel delta means right minus left.
    if usePerLegFlight && isfinite(flightLenTargetValue(k))
        for ii = 1:2
            legIndex = idx(ii);
            P(legIndex) = 0.5 * (cp.lenKpFlight * (flightLenTargetValue(k) - est.legLen(legIndex)) - ...
                cp.lenKdFlight * (est.legLenRate(legIndex) - flightLenRateTarget(k)));
        end
        % The unsaturated per-leg linear controller already conserves the pair
        % sum. Add the roll-moment split afterwards as an equal-and-opposite
        % left/right bias so that conservation is preserved exactly.
        P(idx(1)) = P(idx(1)) + 0.5 * deltaP(k);
        P(idx(2)) = P(idx(2)) - 0.5 * deltaP(k);
    else
        P(idx(1)) = 0.5 * pairP(k) + 0.5 * deltaP(k);
        P(idx(2)) = 0.5 * pairP(k) - 0.5 * deltaP(k);
    end
    if usePerLegHorizontal
        % Apply the linear foot-position feedback to each physical leg. The
        % deviation terms sum to zero within the pair, while any nonlinear or
        % attitude-feedforward part of the pair command is split evenly. The
        % pair horizontal-force sum is therefore conserved exactly.
        legX = est.legForward(idx);
        legVX = est.legForwardRate(idx);
        kpSwing = horizontalPlan.kp;
        kdSwing = horizontalPlan.kd;
        targetX = horizontalPlan.target(k);
        targetVX = 0.0;
        if isfield(horizontalPlan, 'rate') && numel(horizontalPlan.rate) == 2
            targetVX = horizontalPlan.rate(k);
        end
        pairLinear = kpSwing * (targetX - mean(legX)) - kdSwing * (mean(legVX) - targetVX);
        extraPair = pairT(k) - pairLinear;
        perLegLinear = kpSwing * (targetX - legX) - kdSwing * (legVX - targetVX);
        T(idx(1)) = 0.5 * perLegLinear(1) + 0.5 * extraPair;
        T(idx(2)) = 0.5 * perLegLinear(2) + 0.5 * extraPair;
    else
        T(idx(1)) = 0.5 * pairT(k);
        T(idx(2)) = 0.5 * pairT(k);
    end
    Fw(idx(1)) = 0.5 * pairFw(k) - 0.5 * deltaFw(k);
    Fw(idx(2)) = 0.5 * pairFw(k) + 0.5 * deltaFw(k);
end

if ~usePerLegFlight && lateralRollTotal ~= 0.0
    contactWeights = double(est.contact(:));
    if sum(contactWeights) < 0.5
        contactWeights = 0.25 * ones(4, 1);
    else
        contactWeights = contactWeights / sum(contactWeights);
    end
    L = lateralRollTotal * contactWeights;
end

dist = struct();
dist.extensionForce = P;
dist.horizontalForce = T;
dist.lateralForce = L;
dist.wheelForce = Fw;
dist.pairVerticalDelta = deltaP(:);
dist.pairWheelDelta = deltaFw(:);
dist.rollMomentCommand = rollMoment;
dist.yawMomentCommand = yawMoment;
dist.lateralRollForceCommand = lateralRollTotal;
end
