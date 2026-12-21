function sched = initGaitScheduler(gait, options)
%INITGAITSCHEDULER Initialize the phase-based contact scheduler state.
%   One shared unwrapped cycle phase advances at 1/cyclePeriod while walking
%   is enabled. Leg phase is mod(cyclePhase + phaseOffset, 1): the leg is in
%   stance below the duty factor and in swing above it. Gait blending
%   interpolates duty, period, and offsets while the shared cycle phase keeps
%   continuity, so no leg ever sees a phase jump.

arguments
    gait struct = tachikomaGaitParams('crawl')
    options.cyclePhase (1, 1) double = NaN
end

sched = struct();
sched.gait = gait;
sched.time = 0.0;

if isnan(options.cyclePhase)
    scan = (0:999) / 1000;
    nSwing = zeros(size(scan));
    for k = 1:numel(scan)
        phases = mod(scan(k) + gait.phaseOffsets, 1);
        nSwing(k) = nnz(phases >= gait.dutyFactor - 1e-12);
    end
    best = min(nSwing);
    candidates = find(nSwing == best);
    % Pick the middle of the first low-swing window so the schedule starts
    % with maximal time before the next swing event.
    runStart = candidates(1);
    runLength = 1;
    bestRunStart = candidates(1);
    bestRunLength = 1;
    for k = 2:numel(candidates)
        if candidates(k) == candidates(k-1) + 1
            runLength = runLength + 1;
        else
            if runLength > bestRunLength
                bestRunLength = runLength;
                bestRunStart = runStart;
            end
            runStart = candidates(k);
            runLength = 1;
        end
    end
    if runLength > bestRunLength
        bestRunLength = runLength;
        bestRunStart = runStart;
    end
    sched.cyclePhase = scan(bestRunStart) + 0.5 * (bestRunLength - 1) / 1000;
else
    sched.cyclePhase = options.cyclePhase;
end

sched.blendActive = false;
sched.blendTime = 0.0;
sched.blendDuration = 0.0;
sched.blendStartGait = gait;
sched.blendTargetGait = gait;

sched.swingStartCount = zeros(4, 1);
sched.swingEndCount = zeros(4, 1);
sched.lastSwingStartTime = -inf(4, 1);
sched.lastSwingEndTime = -inf(4, 1);
sched.inSwing = false(4, 1);
sched.legPhase = mod(sched.cyclePhase + gait.phaseOffsets, 1);
end
