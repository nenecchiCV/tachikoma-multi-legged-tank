function [sched, out] = updateGaitScheduler(sched, dt, walking)
%UPDATEGAITSCHEDULER Advance the phase-based contact schedule by one step.
%   While WALKING is true the shared cycle phase advances at 1/cyclePeriod.
%   While it is false the phase holds, which parks every leg in its current
%   contact state; use the stand gait or a parked all-stance phase for a
%   controlled stop. Output fields describe, for each leg, the scheduled
%   contact state and normalized progress through stance and swing.

if nargin < 3 || isempty(walking)
    walking = true;
end

gait = sched.gait;
if sched.blendActive
    sched.blendTime = sched.blendTime + dt;
    ratio = min(sched.blendTime / max(sched.blendDuration, 1e-9), 1.0);
    gait = blendGaitParameters(sched.blendStartGait, sched.blendTargetGait, ratio);
    sched.gait = gait;
    if ratio >= 1.0
        sched.blendActive = false;
        sched.gait = sched.blendTargetGait;
    end
end

if walking
    sched.cyclePhase = sched.cyclePhase + dt / gait.cyclePeriod;
end
sched.time = sched.time + dt;

legPhase = mod(sched.cyclePhase + gait.phaseOffsets, 1);
inSwing = legPhase >= gait.dutyFactor;
events = struct();
events.swingStart = false(4, 1);
events.swingEnd = false(4, 1);
for leg = 1:4
    if inSwing(leg) && ~sched.inSwing(leg)
        events.swingStart(leg) = true;
        sched.swingStartCount(leg) = sched.swingStartCount(leg) + 1;
        sched.lastSwingStartTime(leg) = sched.time;
    elseif ~inSwing(leg) && sched.inSwing(leg)
        events.swingEnd(leg) = true;
        sched.swingEndCount(leg) = sched.swingEndCount(leg) + 1;
        sched.lastSwingEndTime(leg) = sched.time;
    end
end
sched.inSwing = inSwing;
sched.legPhase = legPhase;

duty = gait.dutyFactor;
swingFraction = max(1 - duty, 1e-9);
out = struct();
out.legPhase = legPhase;
out.scheduledContact = ~inSwing;
out.inSwing = inSwing;
out.swingProgress = min(max((legPhase - duty) / swingFraction, 0), 1);
out.stanceProgress = min(legPhase / max(duty, 1e-9), 1);
out.events = events;
out.gait = gait;
% Time within the current swing/stance interval, normalized to seconds, for
% foothold and body-trajectory prediction.
out.timeToSwingEnd = zeros(4, 1);
out.timeToSwingStart = zeros(4, 1);
for leg = 1:4
    if inSwing(leg)
        out.timeToSwingEnd(leg) = (1 - legPhase(leg)) * gait.cyclePeriod;
        out.timeToSwingStart(leg) = 0.0;
    else
        out.timeToSwingEnd(leg) = 0.0;
        out.timeToSwingStart(leg) = (duty - legPhase(leg)) * gait.cyclePeriod;
    end
end
end

function gait = blendGaitParameters(gaitFrom, gaitTo, ratio)
% Linear blend of duty and period. Phase offsets move along their shortest
% circular paths, and the shared cycle phase keeps per-leg phase continuous.
gait = gaitTo;
gait.dutyFactor = (1 - ratio) * gaitFrom.dutyFactor + ratio * gaitTo.dutyFactor;
gait.cyclePeriod = (1 - ratio) * gaitFrom.cyclePeriod + ratio * gaitTo.cyclePeriod;
offsets = zeros(4, 1);
for leg = 1:4
    delta = mod(gaitTo.phaseOffsets(leg) - gaitFrom.phaseOffsets(leg) + 0.5, 1) - 0.5;
    offsets(leg) = mod(gaitFrom.phaseOffsets(leg) + ratio * delta, 1);
end
gait.phaseOffsets = offsets;
gait.stepHeight = (1 - ratio) * gaitFrom.stepHeight + ratio * gaitTo.stepHeight;
gait.strideLength = (1 - ratio) * gaitFrom.strideLength + ratio * gaitTo.strideLength;
gait.name = gaitFrom.name + "->" + gaitTo.name;
end
