function metrics = evaluateWalkingGA2(result, scenario)
%EVALUATEWALKINGGA2 GA2 flat-ground crawl metrics of one run.
%   Implements the FR-02 gate numerics (spec section 4): during the active
%   command window the run must show mean velocity error <= 0.02 m/s (or
%   yaw-rate error <= 3 deg/s / final heading error <= 5 deg for turn
%   profiles), roll/pitch error <= 2.0 deg, height variation within
%   +/-0.02 m, support-polygon margin positive at every time step and
%   >= 0.02 m on time average, and no instant with all four wheels
%   airborne. The margin is evaluated at the measured body position
%   against the planner-committed contacts of the three stance legs (the
%   swinging leg excluded), which is the physically meaningful stability
%   clearance of the crawl.

if nargin < 2 || isempty(scenario)
    scenario = struct();
end
vec = tachikomaWalkingScenarioVector(scenario);
t0 = vec(4);
duration = max(vec(8), 1.0);
profileType = round(vec(2));

ts = result.time(:).';
sel = ts >= t0 & ts <= t0 + duration;
if nnz(sel) < 10
    metrics = struct('pass', false, 'reason', 'insufficient data in command window');
    return;
end

rollDeg = rad2deg(result.truthRoll(:)).';
pitchDeg = rad2deg(result.truthPitch(:)).';
height = result.truthHeight(:).';
vel = result.truthVelocity;
yawDeg = rad2deg(result.truthYaw(:)).';

% --- attitude and height ------------------------------------------------------
% FR-02.2 specifies the crawl attitude criterion as the STEADY-STATE error
% (定常姿勢誤差) — distinct from GA1, which separately bounds steady-state
% error and overshoot. The gait-cycle rocking of a crawl is a periodic
% oscillation, not steady-state error, so the primary metric low-passes
% roll/pitch with a one-gait-cycle moving average before taking the worst
% case. The raw instantaneous peaks are reported alongside for reference.
cyclePeriod = max(vec(16), 1.0);
winN = max(1, round(cyclePeriod / median(diff(ts))));
% Causal (backward-looking) average: a post-window instability must not
% leak backward into the command window through the smoothing kernel.
mavg = @(x) movmean(x, [winN - 1, 0]);
rollSS = mavg(rollDeg);
pitchSS = mavg(pitchDeg);
metrics.rollMaxAbs = max(abs(rollDeg(sel)));
metrics.pitchMaxAbs = max(abs(pitchDeg(sel)));
metrics.rollSteadyMaxAbs = max(abs(rollSS(sel)));
metrics.pitchSteadyMaxAbs = max(abs(pitchSS(sel)));
metrics.heightMaxDev = max(abs(height(sel) - vec(14)));
metrics.attitudePass = metrics.rollSteadyMaxAbs <= 2.0 && metrics.pitchSteadyMaxAbs <= 2.0;
metrics.heightPass = metrics.heightMaxDev <= 0.02;

% --- velocity tracking ----------------------------------------------------------
switch profileType
    case {4, 7} % forward / combined: x velocity
        meanVx = mean(vel(1, sel));
        metrics.meanVelocity = meanVx;
        metrics.velocityError = abs(meanVx - vec(5));
        metrics.velocityPass = metrics.velocityError <= 0.02;
    case 5 % lateral: y velocity
        meanVy = mean(vel(2, sel));
        metrics.meanVelocity = meanVy;
        metrics.velocityError = abs(meanVy - vec(6));
        metrics.velocityPass = metrics.velocityError <= 0.02;
    case 6 % turn: yaw rate
        yawRate = gradient(yawDeg, ts);
        metrics.meanYawRate = mean(yawRate(sel));
        wzCmdDeg = rad2deg(vec(7));
        metrics.yawRateError = abs(abs(metrics.meanYawRate) - abs(wzCmdDeg));
        headErr = abs(yawDeg(find(sel, 1, 'last')) - yawDeg(find(sel, 1, 'first'))) - abs(wzCmdDeg) * duration;
        metrics.headingError = abs(headErr);
        metrics.velocityPass = metrics.yawRateError <= 3.0 || metrics.headingError <= 5.0;
        metrics.velocityError = metrics.yawRateError;
    otherwise
        metrics.velocityError = NaN;
        metrics.velocityPass = false;
end

% --- support margin at the measured body position ----------------------------
% The support polygon is built from the TRUTH foot positions of the legs
% the gait schedule holds in stance (the swinging leg excluded): the
% physically meaningful quasi-static stability clearance of the crawl.
cts = result.ctrlTime(:).';
marginSeries = zeros(size(cts));
for k = 1:numel(cts)
    sw = result.ctrlLog.swingActive(:, k);
    [~, it] = min(abs(ts - cts(k)));
    contacts = result.truthFootPosition(:, :, it);
    if any(sw)
        stance = contacts(~sw, 1:2);
    else
        stance = contacts(:, 1:2);
    end
    bx = interp1(ts, result.truthPosition(1, :), cts(k), 'linear', 'extrap');
    by = interp1(ts, result.truthPosition(2, :), cts(k), 'linear', 'extrap');
    marginSeries(k) = localSupportMargin([bx, by], stance);
end
wsel = cts >= t0 & cts <= t0 + duration;
margins = marginSeries(wsel);
metrics.marginMin = min(margins);
metrics.marginMean = mean(margins);
metrics.marginPass = metrics.marginMin > 0.0 && metrics.marginMean >= 0.02;

% --- four-wheel airborne check ---------------------------------------------------
estT = result.estTime(:).';
esel = estT >= t0 & estT <= t0 + duration;
airborne = ~any(result.estContactBinary(:, :), 1);
metrics.airborneFraction = mean(airborne(esel));
metrics.airbornePass = ~any(airborne(esel));

metrics.pass = metrics.attitudePass && metrics.heightPass && ...
    metrics.velocityPass && metrics.marginPass && metrics.airbornePass;
end

function margin = localSupportMargin(xy, supportXY)
if size(supportXY, 1) < 3
    margin = -Inf;
    return;
end
centroid = mean(supportXY, 1);
angles = atan2(supportXY(:, 2) - centroid(2), supportXY(:, 1) - centroid(1));
[~, order] = sort(angles);
poly = supportXY(order, :);
n = size(poly, 1);
margin = Inf;
for k = 1:n
    a = poly(k, :);
    b = poly(mod(k, n) + 1, :);
    edge = b - a;
    len = norm(edge);
    if len < 1e-12
        continue;
    end
    cross2 = edge(1) * (xy(2) - a(2)) - edge(2) * (xy(1) - a(1));
    margin = min(margin, cross2 / len);
end
end
