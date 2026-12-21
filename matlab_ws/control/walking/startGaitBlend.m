function sched = startGaitBlend(sched, targetGait, blendDuration)
%STARTGAITBLEND Begin a continuous transition toward another gait (GAIT_BLEND).
%   Duty, cycle period, step height, stride, and phase offsets are blended
%   linearly over BLENDDURATION seconds. Because the shared cycle phase keeps
%   advancing without jumps, every leg keeps phase continuity through the
%   transition. Blending toward a gait whose offsets are already active is a
%   no-op.

if nargin < 3 || isempty(blendDuration)
    blendDuration = 2.0 * targetGait.cyclePeriod;
end
sameOffsets = all(abs(mod(targetGait.phaseOffsets - sched.gait.phaseOffsets + 0.5, 1) - 0.5) < 1e-9);
sameTiming = abs(targetGait.dutyFactor - sched.gait.dutyFactor) < 1e-9 && ...
    abs(targetGait.cyclePeriod - sched.gait.cyclePeriod) < 1e-9;
if sameOffsets && sameTiming
    sched.gait = targetGait;
    sched.blendActive = false;
    return;
end
sched.blendActive = true;
sched.blendTime = 0.0;
sched.blendDuration = blendDuration;
sched.blendStartGait = sched.gait;
sched.blendTargetGait = targetGait;
end
