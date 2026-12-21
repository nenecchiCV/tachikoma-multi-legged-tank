function [benchLog, summary] = simulateWalkingSwingBench(options)
%SIMULATEWALKINGSWINGBENCH Swing-leg touchdown accuracy bench (issue #51).
%   Drives the walking force controller with a synthetic crawl swing of the
%   front-left leg while the body is held static by the three stance legs.
%   The swing leg tracks the MIT position command with a velocity-limited
%   ideal servo model — the bench verifies the command chain (foothold
%   target -> Bezier path -> hip-centered transform -> IK -> FK) lands the
%   foot on the planned foothold, and that the early/late contact adaptation
%   of Bledt 2018 behaves correctly. Dynamic tracking fidelity of the joint
%   servos is a plant-level property covered by the MIL harness, not by this
%   unit bench.

arguments
    options.dt (1, 1) double = 0.002
    options.strideLength (1, 1) double = 0.08
    options.scenario (1, :) char {mustBeMember(options.scenario, {'nominal', 'earlyContact', 'lateContact'})} = 'nominal'
    options.maxJointRate (1, 1) double = 12.0
end

skeleton = tachikomaSkeletonParams();
g = skeleton.geometry;
L = g.thighLength;
elbowSigns = [1.0; 1.0; -1.0; -1.0];
dt = options.dt;

% --- static body and nominal stance contacts ----------------------------------
bodyPos = [0.0; 0.0; 0.34];
contactsWorld = [0.18, 0.13, 0.0; 0.18, -0.13, 0.0; -0.18, 0.13, 0.0; -0.18, -0.13, 0.0];
jointPos = zeros(4, 3);
for leg = 1:4
    hipWorld = bodyPos + [g.hipPositions(leg, 1:2), 0.0].';
    footCenter = contactsWorld(leg, :).' + [0.0; 0.0; g.wheelRadius];
    jointPos(leg, :) = legInverseKinematics3D((footCenter - hipWorld).', L, elbowSigns(leg));
end

% --- swing timing from the crawl gait ------------------------------------------
gait = tachikomaGaitParams('crawl');
swingDuration = (1.0 - gait.dutyFactor) * gait.cyclePeriod;
liftoff = contactsWorld(1, :);
touchdown = liftoff + [options.strideLength, 0.0, 0.0];

state = struct('position', bodyPos, 'velocity', zeros(3, 1), 'euler', zeros(3, 1), ...
    'bodyRate', zeros(3, 1), 'jointPosition', jointPos, 'jointVelocity', zeros(4, 3), ...
    'measuredContact', true(4, 1));
state.measuredContact(1) = false;

ctrl = initWalkingForceController();
tEnd = swingDuration + 0.4;
steps = round(tEnd / dt);
benchLog = struct();
benchLog.time = zeros(steps, 1);
benchLog.footWorld = zeros(steps, 3);
benchLog.swingFootTarget = zeros(steps, 3);
benchLog.swingProgress = zeros(steps, 1);
benchLog.probeDepth = zeros(steps, 1);
benchLog.effectiveStance = false(steps, 4);

touchdownError = [];
touchdownStep = 0;
for k = 1:steps
    t = (k - 1) * dt;
    progress = min(t / swingDuration, 1.0);

    % Scenario-specific contact injection.
    switch options.scenario
        case 'nominal'
            if progress >= 1.0
                state.measuredContact(1) = true;
            end
        case 'earlyContact'
            if progress >= 0.7
                state.measuredContact(1) = true;
            end
        case 'lateContact'
            % Contact appears only after the probe descended 12 mm below the
            % planned surface.
            if progress >= 1.0 && ctrl.probeDepth(1) >= 0.012
                state.measuredContact(1) = true;
            end
    end

    plan = struct();
    plan.time = t;
    % The planner schedules the swing by phase; a late-contacted leg keeps
    % swinging (probing) until the foot finds the ground.
    plan.swingActive = [progress < 1.0 || ~state.measuredContact(1); false; false; false];
    plan.swingProgress = [progress; 0.0; 0.0; 0.0];
    plan.swingLiftoffWorld = [liftoff; contactsWorld(2:end, :)];
    plan.footholdTargetsWorld = [touchdown; contactsWorld(2:end, :)];
    plan.contactsWorld = contactsWorld;
    plan.gait = gait;
    plan.stepHeight = 0.04;
    plan.bodyRefXY = [0.0; 0.0];
    plan.bodyRefZ = 0.34;
    plan.bodyRefVelXY = [0.0; 0.0];
    plan.yaw = 0.0;

    [ctrl, cmd, info] = updateWalkingForceController(ctrl, state, plan, dt); %#ok<ASGLU>

    % Ideal servo tracking: joints move toward qDes limited by the joint rate.
    for leg = 1:4
        for jointType = 1:3
            delta = cmd.qDes(leg, jointType) - state.jointPosition(leg, jointType);
            maxStep = options.maxJointRate * dt;
            state.jointPosition(leg, jointType) = state.jointPosition(leg, jointType) + ...
                min(max(delta, -maxStep), maxStep);
        end
    end

    % Forward-kinematics contact-point position of the swing leg.
    legKin = jointToLeg3D(state.jointPosition, zeros(4, 3), L);
    hipWorld1 = bodyPos + [g.hipPositions(1, 1:2), 0.0].';
    footWorld = (hipWorld1 + legKin.position(1, :).').' - [0.0, 0.0, g.wheelRadius];

    benchLog.time(k) = t;
    benchLog.footWorld(k, :) = footWorld;
    benchLog.swingFootTarget(k, :) = info.swingFootWorld(1, :);
    benchLog.swingProgress(k) = progress;
    benchLog.probeDepth(k) = ctrl.probeDepth(1);
    benchLog.effectiveStance(k, :) = info.effectiveStance(:).';

    if isempty(touchdownError) && state.measuredContact(1) && k > 1
        touchdownError = footWorld - touchdown;
        touchdownStep = k;
    end
end

summary = struct();
summary.scenario = options.scenario;
summary.swingDuration = swingDuration;
if ~isempty(touchdownError)
    summary.touchdownErrorXYZ = touchdownError;
    summary.touchdownErrorNorm = norm(touchdownError);
    summary.touchdownTime = benchLog.time(touchdownStep);
else
    summary.touchdownErrorXYZ = [NaN, NaN, NaN];
    summary.touchdownErrorNorm = NaN;
    summary.touchdownTime = NaN;
end
summary.maxProbeDepth = max(benchLog.probeDepth);
summary.finalProbeDepth = benchLog.probeDepth(end);
summary.swingEndedInStance = benchLog.effectiveStance(end, 1);
end
