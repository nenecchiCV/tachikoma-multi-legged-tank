function dist = distributePairCommand4Leg(u, est, cp)
%DISTRIBUTEPAIRCOMMAND4LEG Distribute front/rear pair commands to four legs.
%   Pair sums are conserved exactly. Roll feedback changes only the left/right
%   split of vertical force, while yaw feedback changes only the left/right
%   split of wheel traction.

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

P = zeros(4, 1);
T = zeros(4, 1);
L = zeros(4, 1);
Fw = zeros(4, 1);
rows = {[1, 2], [3, 4]};
for k = 1:2
    idx = rows{k};
    % Left is the first element of each pair. Positive delta means left minus
    % right vertical force; positive wheel delta means right minus left.
    P(idx(1)) = 0.5 * pairP(k) + 0.5 * deltaP(k);
    P(idx(2)) = 0.5 * pairP(k) - 0.5 * deltaP(k);
    T(idx(1)) = 0.5 * pairT(k);
    T(idx(2)) = 0.5 * pairT(k);
    Fw(idx(1)) = 0.5 * pairFw(k) - 0.5 * deltaFw(k);
    Fw(idx(2)) = 0.5 * pairFw(k) + 0.5 * deltaFw(k);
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
end
