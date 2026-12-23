function planner = initWalkingPlanner(options)
%INITWALKINGPLANNER Initialize the online walking planner state (A1-3..A1-5).
%   The planner runs at the upper-planning rate (20-100 Hz, called once per
%   control tick here) and produces, for the current gait schedule, the
%   per-leg foothold targets, the committed contact set, and the body
%   reference position/velocity with a quasi-static stability guarantee:
%   the body reference is pulled toward the maximum-margin point of the
%   support triangle of the swing leg that is active or imminent, so the
%   center-of-mass projection stays inside the moving support polygon.
%
%   Frames: the planner works in the gravity-aligned world frame. Foothold
%   selection works in the body-yaw frame, which coincides with the
%   robot-centric height-map frame of the perception layer.

arguments
    options.gait struct = tachikomaGaitParams('crawl')
    options.skeleton struct = tachikomaSkeletonParams()
    options.stabilityMargin (1, 1) double = 0.03
    options.correctionGain (1, 1) double = 8.0
    options.maxCorrectionSpeed (1, 1) double = 0.25
    options.maxCommandSpeed (1, 1) double = 0.30
    options.bodyHeight (1, 1) double = 0.34
    options.stepHeight (1, 1) double = NaN
    options.initialYaw (1, 1) double = 0.0
    options.useIntersectionTargeting (1, 1) logical = false
    options.targetMarginScale (1, 1) double = 1.6
    options.propulsionMultiplex (1, 1) logical = false
end

skeleton = options.skeleton;
g = skeleton.geometry;

planner = struct();
planner.gait = options.gait;
planner.scheduler = initGaitScheduler(options.gait);
planner.skeleton = skeleton;
planner.stabilityMargin = options.stabilityMargin;
planner.correctionGain = options.correctionGain;
planner.maxCorrectionSpeed = options.maxCorrectionSpeed;
planner.maxCommandSpeed = options.maxCommandSpeed;
planner.bodyHeight = options.bodyHeight;
if isnan(options.stepHeight)
    planner.stepHeight = options.gait.stepHeight;
else
    planner.stepHeight = options.stepHeight;
end
planner.time = 0.0;
planner.yaw = options.initialYaw;

% Contacts start at the nominal gait-ready formation: wheels below the hips
% on flat ground at the reference body height.
contacts = zeros(4, 3);
for leg = 1:4
    contacts(leg, :) = [g.hipPositions(leg, 1:2), 0.0];
end
planner.contactsWorld = contacts;
planner.footholdTargets = contacts;
planner.swingActive = false(4, 1);
planner.swingLiftoff = contacts;
planner.swingTargetIndex = zeros(4, 1);

planner.bodyRefXY = [0.0; 0.0];
planner.marchXY = [0.0; 0.0];
planner.bodyRefZ = options.bodyHeight;
planner.bodyRefVelXY = [0.0; 0.0];
planner.stabilityTargetWorld = [0.0; 0.0];
planner.supportMargin = Inf;
planner.activeConstraintLeg = 0;
planner.footholdLog = zeros(0, 5);
planner.stepCount = 0;
planner.useIntersectionTargeting = options.useIntersectionTargeting;
planner.targetMarginScale = options.targetMarginScale;
planner.propulsionMultiplex = options.propulsionMultiplex;
end
