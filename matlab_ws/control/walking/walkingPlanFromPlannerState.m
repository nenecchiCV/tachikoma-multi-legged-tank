function plan = walkingPlanFromPlannerState(planner)
%WALKINGPLANFROMPLANNERSTATE Rebuild the planner-output struct from state.
%   updateWalkingPlanner returns most of its output as a deterministic
%   function of the planner state, so the force layer can be fed between
%   planning ticks without caching a duplicate copy of the output across
%   the harness state packing. The schedule-derived fields replicate the
%   updateGaitScheduler output computation exactly.

gait = planner.gait;
legPhase = planner.scheduler.legPhase;
duty = gait.dutyFactor;
swingFraction = max(1 - duty, 1e-9);
inSwing = legPhase >= duty;

timeToSwingEnd = zeros(4, 1);
timeToSwingStart = zeros(4, 1);
for leg = 1:4
    if inSwing(leg)
        timeToSwingEnd(leg) = (1 - legPhase(leg)) * gait.cyclePeriod;
    else
        timeToSwingStart(leg) = (duty - legPhase(leg)) * gait.cyclePeriod;
    end
end

plan = struct();
plan.gait = gait;
plan.legPhase = legPhase;
plan.scheduledContact = ~inSwing;
plan.swingProgress = min(max((legPhase - duty) / swingFraction, 0), 1);
plan.events = struct('swingStart', false(4, 1), 'swingEnd', false(4, 1));
plan.contactsWorld = planner.contactsWorld;
plan.footholdTargetsWorld = planner.footholdTargets;
plan.swingActive = planner.swingActive;
plan.swingLiftoffWorld = planner.swingLiftoff;
plan.bodyRefXY = planner.bodyRefXY;
plan.bodyRefZ = planner.bodyRefZ;
plan.bodyRefVelXY = planner.bodyRefVelXY;
plan.yaw = planner.yaw;
plan.stabilityTargetWorld = planner.stabilityTargetWorld;
plan.supportMargin = planner.supportMargin;
plan.activeConstraintLeg = planner.activeConstraintLeg;
plan.stepHeight = planner.stepHeight;
plan.timeToSwingEnd = timeToSwingEnd;
plan.timeToSwingStart = timeToSwingStart;
plan.time = planner.time;
plan.swingDuration = (1.0 - duty) * gait.cyclePeriod;
end
