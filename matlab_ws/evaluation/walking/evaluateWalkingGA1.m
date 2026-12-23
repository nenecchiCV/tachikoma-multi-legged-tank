function metrics = evaluateWalkingGA1(result, scenario)
%EVALUATEWALKINGGA1 GA1 static-posture step-response metrics of one run.
%   Implements the FR-02.3 gate numerics: for the roll/pitch/height step
%   profile (0 -> +amp -> -amp -> 0 with poseStepDwell per segment), compute
%   per-step settling time, steady-state error and overshoot, plus the
%   standstill horizontal drift of the final zero segment. Gate limits:
%   settling <= 2.0 s, roll/pitch steady error <= 1.0 deg, overshoot
%   <= 2.0 deg, height steady error <= 0.01 m, overshoot <= 0.01 m,
%   standstill drift <= 0.012 m.

if nargin < 2 || isempty(scenario)
    scenario = struct();
end
vec = tachikomaWalkingScenarioVector(scenario);
dwell = max(vec(12), 0.5);
t0 = vec(4); % tCommandStart
profileType = round(vec(2));

ts = result.time(:).';
switch profileType
    case 1
        response = rad2deg(result.truthRoll(:)).';
        channel = 'roll';
        amp = rad2deg(vec(9));
        steadyTol = 1.0;
        overTol = 2.0;
    case 2
        response = rad2deg(result.truthPitch(:)).';
        channel = 'pitch';
        amp = rad2deg(vec(10));
        steadyTol = 1.0;
        overTol = 2.0;
    case 3
        response = result.truthHeight(:).';
        channel = 'height';
        amp = vec(11);
        steadyTol = 0.01;
        overTol = 0.01;
    otherwise
        error('evaluateWalkingGA1:badProfile', 'profile type %d is not a GA1 step profile.', profileType);
end
if channel ~= "height"
    baseLevel = 0.0;
else
    baseLevel = vec(14);
end

% Step instants: transitions at tau = dwell, 2*dwell, 3*dwell after tCommandStart.
stepTimes = t0 + dwell * (1:3);
targets = [baseLevel + amp, baseLevel - amp, baseLevel];

steps = struct('time', {}, 'target', {}, 'settlingTime', {}, ...
    'steadyError', {}, 'overshoot', {}, 'pass', {});
for k = 1:3
    tStep = stepTimes(k);
    target = targets(k);
    % evaluation window: step instant to end of dwell (or end of data)
    tEnd = tStep + dwell;
    sel = ts >= tStep & ts < min(tEnd, ts(end));
    tw = ts(sel) - tStep;
    rw = response(sel);
    err = rw - target;
    % steady state: last 40% of the dwell
    selSS = tw >= 0.6 * dwell;
    if any(selSS)
        steadyError = mean(err(selSS));
    else
        steadyError = NaN;
    end
    % settling: first time after which |err| stays within steadyTol
    within = abs(err) <= steadyTol;
    settlingTime = NaN;
    idx = numel(within);
    while idx >= 1 && within(idx)
        idx = idx - 1;
    end
    firstOutside = idx + 1; % from here to end, all within
    if firstOutside <= numel(tw)
        % the settle instant is the time of the last sample that was outside +dt,
        % i.e. the first sample of the permanent-within run
        settlingTime = tw(firstOutside);
    end
    if all(within)
        settlingTime = 0.0;
    end
    % overshoot: largest excursion past the target in the step direction
    prevTarget = baseLevel;
    if k == 2
        prevTarget = baseLevel + amp;
    elseif k == 3
        prevTarget = baseLevel - amp;
    end
    stepDir = sign(target - prevTarget);
    if stepDir == 0.0
        stepDir = 1.0;
    end
    overshoot = max(0.0, max(stepDir * err));
    pass = (isfinite(settlingTime) && settlingTime <= 2.0) && ...
        abs(steadyError) <= steadyTol && overshoot <= overTol;
    steps(k).time = tStep;
    steps(k).target = target;
    steps(k).settlingTime = settlingTime;
    steps(k).steadyError = steadyError;
    steps(k).overshoot = overshoot;
    steps(k).pass = pass;
end

% Standstill drift: horizontal translation over the final zero segment.
selFinal = ts >= stepTimes(3) + 1.0;
if nnz(selFinal) > 10
    xy = result.truthPosition(1:2, selFinal);
    drift = max(sqrt(sum((xy - xy(:, 1)).^2, 1)));
else
    drift = NaN;
end

metrics = struct();
metrics.channel = channel;
metrics.steps = steps;
metrics.standstillDrift = drift;
metrics.worstSettlingTime = max([steps.settlingTime]);
metrics.worstSteadyError = max(abs([steps.steadyError]));
metrics.worstOvershoot = max([steps.overshoot]);
metrics.pass = all([steps.pass]) && (isnan(drift) || drift <= 0.012);
end
