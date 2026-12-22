function [planner, out] = updateWalkingPlanner(planner, input, dt)
%UPDATEWALKINGPLANNER One planning tick of the online walking planner.
%   INPUT fields:
%     velocityCommand  [vx vy wz] in the body frame (m/s, m/s, rad/s)
%     walking          logical, false parks the schedule in its current state
%     terrainFeatures  [] or preprocessTachikomaHeightMap output extended
%                      with a .height layer (robot-centric, world heights)
%   The planner is open-loop with respect to execution: contacts are
%   committed when their swing ends, assuming the swing controller lands on
%   the planned target. Stage 3 closes the loop with measured contacts.

if nargin < 3 || isempty(dt)
    dt = 0.02;
end
cmd = input.velocityCommand(:);
walking = isfield(input, 'walking') && input.walking;
if ~isfield(input, 'walking')
    walking = true;
end
terrain = [];
if isfield(input, 'terrainFeatures')
    terrain = input.terrainFeatures;
end

[scheduler, schedOut] = updateGaitScheduler(planner.scheduler, dt, walking);
planner.scheduler = scheduler;
gait = schedOut.gait;
planner.gait = gait;
planner.time = planner.time + dt;

cy = cos(planner.yaw);
sy = sin(planner.yaw);
rotW = [cy, -sy; sy, cy];   % body-to-world yaw rotation

bodyVelWorld = rotW * cmd(1:2);
speed = norm(bodyVelWorld);
if speed > planner.maxCommandSpeed
    bodyVelWorld = bodyVelWorld * planner.maxCommandSpeed / speed;
end

% --- swing events: pick footholds, commit touchdowns ----------------------
for leg = 1:4
    if schedOut.events.swingStart(leg)
        planner.swingActive(leg) = true;
        planner.swingLiftoff(leg, :) = planner.contactsWorld(leg, :);
        context = buildFootholdContext(planner, leg, bodyVelWorld, cmd, ...
            rotW, terrain, schedOut);
        selection = selectTachikomaFoothold(leg, context);
        targetWorldXY = planner.bodyRefXY.' + (rotW * selection.xy.').';
        planner.footholdTargets(leg, :) = [targetWorldXY, selection.height];
        planner.footholdLog(end+1, :) = [planner.time, leg, targetWorldXY, selection.height]; %#ok<AGROW>
        planner.stepCount = planner.stepCount + 1;
    end
    if schedOut.events.swingEnd(leg) && planner.swingActive(leg)
        planner.swingActive(leg) = false;
        planner.contactsWorld(leg, :) = planner.footholdTargets(leg, :);
    end
end

% --- stability target -----------------------------------------------------
% The active constraint is the support triangle of the three legs that
% exclude the swinging leg; in all-stance it is the triangle of the leg that
% swings next, so the body pre-shifts before liftoff (A1-5). While the
% schedule is parked (not walking) no swing is imminent, so the target uses
% the full four-leg support polygon instead: the body then settles at the
% maximum-margin centered stance instead of being dragged toward a
% pre-shift triangle that never becomes active (issue #53 integration).
swinging = find(planner.swingActive, 1);
timeToSwing = schedOut.timeToSwingStart;
timeToSwing(planner.swingActive) = Inf;
[~, orderByStart] = sort(timeToSwing);
if ~isempty(swinging)
    exclusionLeg = swinging;
elseif walking
    exclusionLeg = orderByStart(1);
else
    exclusionLeg = 0;
end
% The body must satisfy the active constraint triangle AND pre-position for
% the next one can optionally be tightened into a shrunk intersection so the
% shift happens while the current swing is still in flight. The replay
% parameter study showed plain single-triangle targeting with enough
% all-stance overlap is the more robust default.
nextExclusion = orderByStart(1);
if nextExclusion == exclusionLeg && numel(orderByStart) > 1
    nextExclusion = orderByStart(2);
end
planner.activeConstraintLeg = exclusionLeg;
stanceMask = true(4, 1);
if exclusionLeg > 0
    stanceMask(exclusionLeg) = false;
end
supportXY = planner.contactsWorld(stanceMask, 1:2);
polygonList = {supportXY};
if planner.useIntersectionTargeting && nextExclusion ~= exclusionLeg
    nextMask = true(4, 1);
    nextMask(nextExclusion) = false;
    polygonList{end+1} = planner.contactsWorld(nextMask, 1:2);
end
% Minimal-shift target: anticipate where the unconstrained progression would
% be when the constraint becomes active, then project that point into the
% shrunk support intersection. Inside the polygons the correction is exactly
% zero, so the body sways only as much as static stability strictly requires.
if ~isempty(swinging)
    timeAhead = schedOut.timeToSwingEnd(exclusionLeg);
elseif exclusionLeg > 0
    timeAhead = schedOut.timeToSwingStart(exclusionLeg);
else
    timeAhead = 0.0;
end
anticipated = planner.bodyRefXY + bodyVelWorld * max(timeAhead, 0.0);
[targetRow, ~] = constrainIntoSupportIntersection(anticipated.', polygonList, planner.stabilityMargin);
planner.stabilityTargetWorld = targetRow(:);

% Quasi-static rebalancing only applies when the gait keeps at least three
% legs down: high duty factors and never more than one swing leg. Dynamic
% gaits (trot) support the body on diagonal pairs whose polygon degenerates
% to a line, so the body reference simply tracks the velocity command and
% balance is left to the stance-force allocation layer.
quasiStatic = gait.dutyFactor >= 0.75 && nnz(planner.swingActive) <= 1;

% --- body reference -------------------------------------------------------
if quasiStatic
    % Pure target-tracking servo: the stability target itself advances at
    % the commanded rate on average, so adding the command velocity here
    % would count it twice and the walked speed would overshoot the command.
    % The velocity cap therefore has to fit the command rate plus the
    % stability correction.
    correction = planner.stabilityTargetWorld - planner.bodyRefXY;
    referenceVelocity = planner.correctionGain * correction;
    maxSpeed = planner.maxCommandSpeed + planner.maxCorrectionSpeed;
    correctionSpeed = norm(referenceVelocity);
    if correctionSpeed > maxSpeed
        referenceVelocity = referenceVelocity * maxSpeed / correctionSpeed;
    end
else
    referenceVelocity = bodyVelWorld;
    if ~walking
        referenceVelocity = [0.0; 0.0];
    end
end
planner.bodyRefVelXY = referenceVelocity;
planner.bodyRefXY = planner.bodyRefXY + referenceVelocity * dt;
if walking
    planner.yaw = planner.yaw + cmd(3) * dt;
end

% --- outputs --------------------------------------------------------------
marginNow = supportMarginAtPoint(planner.bodyRefXY, supportXY);
planner.supportMargin = marginNow;

out = struct();
out.gait = gait;
out.legPhase = schedOut.legPhase;
out.scheduledContact = schedOut.scheduledContact;
out.swingProgress = schedOut.swingProgress;
out.events = schedOut.events;
out.contactsWorld = planner.contactsWorld;
out.footholdTargetsWorld = planner.footholdTargets;
out.swingActive = planner.swingActive;
out.swingLiftoffWorld = planner.swingLiftoff;
out.bodyRefXY = planner.bodyRefXY;
out.bodyRefZ = planner.bodyRefZ;
out.bodyRefVelXY = planner.bodyRefVelXY;
out.yaw = planner.yaw;
out.stabilityTargetWorld = planner.stabilityTargetWorld;
out.supportMargin = marginNow;
out.activeConstraintLeg = exclusionLeg;
out.stepHeight = planner.stepHeight;
out.timeToSwingEnd = schedOut.timeToSwingEnd;
out.timeToSwingStart = schedOut.timeToSwingStart;
out.time = planner.time;
out.swingDuration = (1.0 - gait.dutyFactor) * gait.cyclePeriod;
end

function context = buildFootholdContext(planner, leg, bodyVelWorld, cmd, rotW, terrain, schedOut)
bodyVelInBody = rotW.' * bodyVelWorld;
contactsInBody = zeros(4, 2);
for k = 1:4
    rel = planner.contactsWorld(k, 1:2).' - planner.bodyRefXY;
    contactsInBody(k, :) = (rotW.' * rel).';
end
context = struct();
context.gait = schedOut.gait;
context.bodyVelocityXY = bodyVelInBody;
context.velocityCommand = cmd;
context.footholdsXY = contactsInBody;
context.footholdActive = ~planner.swingActive;
context.footholdActive(leg) = false;
context.terrainFeatures = terrain;
context.timeToTouchdown = schedOut.timeToSwingEnd(leg);
context.bodyHeight = planner.bodyRefZ;
end

function margin = supportMarginAtPoint(xy, supportXY)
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
    % Distance from point to the edge line. The polygon is ordered
    % counterclockwise around its centroid, so the interior lies to the left
    % of every edge and the left-side distance is positive inside.
    cross2 = edge(1) * (xy(2) - a(2)) - edge(2) * (xy(1) - a(1));
    signedDistance = cross2 / len;
    margin = min(margin, signedDistance);
end
end
