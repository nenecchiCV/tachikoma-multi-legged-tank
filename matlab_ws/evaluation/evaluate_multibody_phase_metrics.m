function phase = evaluate_multibody_phase_metrics(result)
%EVALUATE_MULTIBODY_PHASE_METRICS Extract phase-wise planar-multibody jump metrics.
%   The function uses evaluation-only truth logs. It aligns the fixed-rate
%   controller/estimator outputs to the variable-rate Simscape sensor log and
%   records takeoff state, per-leg liftoff timing, edge clearance, wall
%   contact, landing state, and terminal mode for the Stage-3 phase benches.

p = tachikomaFrameParams();
cpEval = tachikomaControllerParams('multibody_baseline');
raw = result.sensRaw;
t = result.time(:).';
N = numel(t);

modeFixed = squeeze(result.mode.Data).';
mode = interp1(result.mode.Time(:).', modeFixed, t, 'previous', 'extrap');
estFixed = result.estState.Data;
if size(estFixed, 1) ~= 41 && size(estFixed, 2) == 41
    estFixed = estFixed.';
end
est = interp1(result.estState.Time(:).', estFixed.', t, 'linear', 'extrap').';

normalFront = raw(26, :) + raw(29, :);
normalRear = raw(32, :) + raw(35, :);
contactFront = normalFront > p.contactThreshold;
contactRear = normalRear > p.contactThreshold;
wallFrontX = raw(28, :);
wallRearX = raw(34, :);
wallFrontZ = raw(29, :);
wallRearZ = raw(35, :);
footBottomFront = raw(18, :) - p.footRadius;
footBottomRear = raw(22, :) - p.footRadius;

idxCrouch = find(mode == cpEval.modeCrouch, 1, 'first');
idxBoost = find(mode == cpEval.modeBoost, 1, 'first');
idxFlight = find(mode == cpEval.modeFlight, 1, 'first');
idxLand = find(mode == cpEval.modeLand, 1, 'first');
idxFinish = find(mode == cpEval.modeFinish, 1, 'first');
idxFault = find(mode == cpEval.modeFault, 1, 'first');

phase = struct();
phase.seed = result.seed;
phase.modeEnd = round(mode(end));
phase.drive = phaseSegment(t, idxCrouch);
phase.crouch = phaseSegment(t, idxBoost);
phase.boostExit = phaseSample(t, idxFlight);
phase.landing = phaseSample(t, idxLand);
phase.finish = phaseSample(t, idxFinish);
phase.fault = phaseSample(t, idxFault);

if ~isempty(idxBoost)
    tBoost = t(idxBoost);
    holdOff = 0.018;
    holdAir = 0.012;
    iLiftF = firstSustainedOff(contactFront, t, tBoost, holdOff);
    iLiftR = firstSustainedOff(contactRear, t, tBoost, holdOff);
    iAir = firstSustainedOn(~contactFront & ~contactRear, t, tBoost, holdAir);
    if isempty(iAir) && ~isempty(iLiftF) && ~isempty(iLiftR)
        iAir = max(iLiftF, iLiftR);
    end
    phase.frontLiftoff = phaseSample(t, iLiftF);
    phase.rearLiftoff = phaseSample(t, iLiftR);
    phase.liftoff = phaseSample(t, iAir);
    if ~isempty(iLiftF) && ~isempty(iLiftR)
        phase.liftoffTimeDelta = t(iLiftF) - t(iLiftR);
    else
        phase.liftoffTimeDelta = NaN;
    end
else
    phase.frontLiftoff = emptyPhaseSample();
    phase.rearLiftoff = emptyPhaseSample();
    phase.liftoff = emptyPhaseSample();
    phase.liftoffTimeDelta = NaN;
end

% The evaluator's MIL-compatible edge clearance is the wheel-contact-point
% height at the first center-x crossing of the riser line. A second windowed
% minimum is retained because the center-line metric can miss a later corner
% strike when attitude or foot swing changes the horizontal ordering.
idxCrossF = find(raw(17, :) >= p.stepX, 1, 'first');
idxCrossR = find(raw(21, :) >= p.stepX, 1, 'first');
phase.crossing.front = phaseSample(t, idxCrossF);
phase.crossing.rear = phaseSample(t, idxCrossR);
phase.crossing.clearance = [NaN; NaN];
phase.crossing.time = [NaN; NaN];
if ~isempty(idxCrossF)
    phase.crossing.clearance(1) = footBottomFront(idxCrossF) - p.stepHeight;
    phase.crossing.time(1) = t(idxCrossF);
end
if ~isempty(idxCrossR)
    phase.crossing.clearance(2) = footBottomRear(idxCrossR) - p.stepHeight;
    phase.crossing.time(2) = t(idxCrossR);
end
phase.minClearance = min(phase.crossing.clearance);
inWindowFront = raw(17, :) >= p.stepX - 0.02 & raw(17, :) <= p.stepX + 0.45;
inWindowRear = raw(21, :) >= p.stepX - 0.02 & raw(21, :) <= p.stepX + 0.45;
windowValues = [];
if any(inWindowFront)
    windowValues = [windowValues, footBottomFront(inWindowFront) - p.stepHeight];
end
if any(inWindowRear)
    windowValues = [windowValues, footBottomRear(inWindowRear) - p.stepHeight];
end
if isempty(windowValues)
    phase.minClearanceWindow = NaN;
else
    phase.minClearanceWindow = min(windowValues);
end

phase.wallPeakX = max([abs(wallFrontX), abs(wallRearX)]);
phase.wallPeakZ = max([abs(wallFrontZ), abs(wallRearZ)]);
flightEnd = N;
if ~isempty(idxLand)
    flightEnd = idxLand;
end
if ~isempty(idxFlight)
    flightIdx = idxFlight:flightEnd;
else
    flightIdx = 1:N;
end
phase.wallPeakFlightX = max([abs(wallFrontX(flightIdx)), abs(wallRearX(flightIdx))]);
phase.wallPeakFlightZ = max([abs(wallFrontZ(flightIdx)), abs(wallRearZ(flightIdx))]);
phase.maxStepContactX = phase.wallPeakX;
phase.maxStepContactZ = phase.wallPeakZ;
phase.normalPeak = [max(normalFront); max(normalRear)];
phase.peakLegPower = [max(raw(43, :) + raw(45, :) + raw(47, :)); ...
    max(raw(44, :) + raw(46, :) + raw(48, :))];
phase.peakPowerTotal = max(sum([raw(43, :) + raw(45, :) + raw(47, :); ...
    raw(44, :) + raw(46, :) + raw(48, :)], 1));
phase.finishReached = ~isempty(idxFinish);
% G2 absolute criterion (replan D2): side-wall contact must be zero over the
% whole run, not only during flight, so a riser strike during boost or LAND
% also fails the gate. The flight-only peak is kept as a diagnostic.
phase.absoluteSuccess = phase.finishReached && isfinite(phase.minClearance) && ...
    phase.minClearance >= 0.051 && phase.wallPeakX < 1.0;

% Attach compact time-aligned state channels needed for reports. These are
% evaluation artifacts only; they do not enter estimation or control.
phase.channels = struct( ...
    'time', t, ...
    'mode', mode, ...
    'normalForce', [normalFront; normalRear], ...
    'contact', [contactFront; contactRear], ...
    'footBottomZ', [footBottomFront; footBottomRear], ...
    'estLen', est(12:13, :), ...
    'estLenRate', est(16:17, :), ...
    'estOmega', est(6, :));
phase.signalCount = N;

function seg = phaseSegment(t, idx)
seg = struct('reached', ~isempty(idx), 'time', NaN, 'x', NaN);
if ~isempty(idx)
    seg.time = t(idx);
end
end

function sample = phaseSample(t, idx)
sample = emptyPhaseSample();
if ~isempty(idx)
    sample.reached = true;
    sample.index = idx;
    sample.time = t(idx);
    sample.x = raw(1, idx);
    sample.z = raw(3, idx);
    sample.vx = raw(2, idx);
    sample.vz = raw(4, idx);
    sample.theta = raw(5, idx);
    sample.omega = raw(6, idx);
    sample.footX = [raw(17, idx); raw(21, idx)];
    sample.footZ = [raw(18, idx); raw(22, idx)];
    sample.footBottomZ = [footBottomFront(idx); footBottomRear(idx)];
    sample.normalForce = [normalFront(idx); normalRear(idx)];
    sample.contact = [contactFront(idx); contactRear(idx)];
    sample.estLen = est(12:13, idx);
    sample.estLenRate = est(16:17, idx);
    sample.estOmega = est(6, idx);
end
end

function sample = emptyPhaseSample()
sample = struct('reached', false, 'index', NaN, 'time', NaN, ...
    'x', NaN, 'z', NaN, 'vx', NaN, 'vz', NaN, 'theta', NaN, 'omega', NaN, ...
    'footX', [NaN; NaN], 'footZ', [NaN; NaN], 'footBottomZ', [NaN; NaN], ...
    'normalForce', [NaN; NaN], 'contact', [false; false], ...
    'estLen', [NaN; NaN], 'estLenRate', [NaN; NaN], 'estOmega', NaN);
end

function idx = firstSustainedOff(contact, t, tStart, holdTime)
idx = firstSustainedOn(~contact, t, tStart, holdTime);
end

function idx = firstSustainedOn(mask, t, tStart, holdTime)
mask = logical(mask(:).');
d = diff([false, mask, false]);
runStart = find(d == 1);
runEnd = find(d == -1) - 1;
idx = [];
for k = 1:numel(runStart)
    s = runStart(k);
    e = runEnd(k);
    if t(e) < tStart
        continue;
    end
    sustainedStart = max(t(s), tStart);
    if t(e) - sustainedStart >= holdTime
        idx = find(t >= sustainedStart, 1, 'first');
        return;
    end
end
end
end
