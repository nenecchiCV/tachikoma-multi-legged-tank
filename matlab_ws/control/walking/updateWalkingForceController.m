function [ctrl, cmd, info] = updateWalkingForceController(ctrl, state, plan, dt)
%UPDATEWALKINGFORCECONTROLLER One tick of the walking force execution layer.
%   STATE carries the estimator-frame body state: position/velocity (3),
%   euler [roll pitch yaw], bodyRate (3), jointPosition/jointVelocity (4x3 in
%   the jointToLeg3D convention), and measuredContact (4 logical). PLAN is the
%   updateWalkingPlanner output of the current tick. The controller never
%   reads plant truth beyond what the estimator interface supplies.
%
%   CMD is the MIT-format command: qDes/qdDes/kp/kd/tauFF rows per leg in the
%   joint actuator order, matching the JointMitCommand bus of issue #43, plus
%   the locked-wheel command. Stance legs receive force-allocated torques
%   mapped through the Jacobian transpose with gravity feedforward; swing
%   legs track Bezier foot paths with joint PD plus gravity feedforward.

if nargin < 4 || isempty(dt)
    dt = 0.002;
end
skeleton = ctrl.skeleton;
g = skeleton.geometry;
linkLength = g.thighLength;
elbowSigns = [1.0; 1.0; -1.0; -1.0];
gravity = 9.80665;

euler = state.euler(:);
yaw = euler(3);
cy = cos(yaw);
sy = sin(yaw);
rotW2 = [cy, -sy; sy, cy];
rotYaw = [cy, -sy, 0.0; sy, cy, 0.0; 0.0, 0.0, 1.0];
rotBody = eulerToRotationMatrix3D(euler);

% --- contact state merge: early/late contact handling (Bledt 2018 style) ---
swingActive = plan.swingActive(:);
measuredContact = state.measuredContact(:);
effectiveStance = ~swingActive;
earlyEvents = zeros(0, 2);
lateEvents = zeros(0, 2);
for leg = 1:4
    % Early contact only counts once the liftoff phase has passed: at swing
    % start the foot is still on the ground by definition, and treating that
    % initial contact as an early touchdown aborts every swing before the
    % foot ever lifts — the leg drags in place and the step never happens
    % (issue #53 integration fix). Contact during the first liftoff fraction
    % of the trajectory is the normal liftoff transient, not a landing.
    liftoffFraction = 0.3;
    if swingActive(leg) && measuredContact(leg) && plan.swingProgress(leg) >= liftoffFraction && plan.swingProgress(leg) < 0.95
        % Early contact: the foot landed ahead of schedule, so the leg joins
        % the stance allocation this very tick and the swing is aborted.
        effectiveStance(leg) = true;
        ctrl.swingContactLatch(leg) = true;
        ctrl.probeDepth(leg) = 0.0;
        earlyEvents(end+1, :) = [plan.time, leg]; %#ok<AGROW>
    elseif swingActive(leg) && measuredContact(leg) && plan.swingProgress(leg) >= liftoffFraction
        effectiveStance(leg) = true;
        ctrl.swingContactLatch(leg) = true;
        ctrl.probeDepth(leg) = 0.0;
    elseif swingActive(leg) && plan.swingProgress(leg) >= 1.0 && ~measuredContact(leg)
        % Late contact: keep descending below the planned surface until the
        % foot finds the ground, then latch into stance.
        ctrl.probeDepth(leg) = ctrl.probeDepth(leg) + ctrl.lateContactDescentRate * dt;
        lateEvents(end+1, :) = [plan.time, leg]; %#ok<AGROW>
    end
    if ~swingActive(leg)
        ctrl.probeDepth(leg) = 0.0;
        ctrl.swingContactLatch(leg) = false;
    end
end
ctrl.earlyContactEvents = [ctrl.earlyContactEvents; earlyEvents];
ctrl.lateContactEvents = [ctrl.lateContactEvents; lateEvents];

% --- body wrench PD in the yaw-aligned gravity frame ----------------------
refPosition = [plan.bodyRefXY; plan.bodyRefZ];
refVelocity = [plan.bodyRefVelXY; 0.0];
posYaw = rotYaw.' * state.position(:);
velYaw = rotYaw.' * state.velocity(:);
refPosYaw = rotYaw.' * refPosition;
refVelYaw = rotYaw.' * refVelocity;
forceYaw = ctrl.mass .* (ctrl.positionKp .* (refPosYaw - posYaw) + ...
    ctrl.positionKd .* (refVelYaw - velYaw));
forceYaw(3) = forceYaw(3) + ctrl.mass * gravity;

% Attitude moment: roll/pitch track the pose command (level when absent),
% yaw toward the planned heading. The small-angle error vector is adequate
% at walking attitudes.
rollRef = 0.0;
pitchRef = 0.0;
if isfield(plan, 'rollReference')
    rollRef = plan.rollReference;
end
if isfield(plan, 'pitchReference')
    pitchRef = plan.pitchReference;
end
attitudeError = [rollRef - euler(1); pitchRef - euler(2); wrapToPiLocal(plan.yaw - euler(3))];
% Roll/pitch integral action (issue #53 integration): the MIL plant carries
% actuator friction and small mass-distribution mismatches that pure
% proportional feedback cannot erase, leaving steady-state attitude offsets
% the GA1 gate does not tolerate. The integral is clamped so its moment
% contribution stays within attitudeKiMomentLimit; yaw gets no integral
% because the heading is free to drift in walking.
if ~isfield(ctrl, 'attitudeIntError')
    ctrl.attitudeIntError = zeros(3, 1);
end
ki = 0.0;
if isfield(ctrl, 'attitudeKi')
    ki = ctrl.attitudeKi;
end
if ki > 0.0
    ctrl.attitudeIntError = ctrl.attitudeIntError + [attitudeError(1); attitudeError(2); 0.0] * dt;
    intLimit = ctrl.attitudeKiMomentLimit / ki;
    ctrl.attitudeIntError = min(max(ctrl.attitudeIntError, -intLimit), intLimit);
else
    ctrl.attitudeIntError = zeros(3, 1);
end
% Euler pitch is positive nose-up, but the wrench moment components follow
% the right-hand rule about the y-left axis, where positive My rotates the
% nose DOWN. The pitch channel of the proportional/integral feedback must
% therefore be negated; the rate damping already enters through the body
% rate component with the correct sign (issue #53 integration fix — the
% uninverted loop was a positive feedback that slowly tipped the robot).
stiffnessMoment = ctrl.attitudeKp .* attitudeError + ki .* ctrl.attitudeIntError;
stiffnessMoment(2) = -stiffnessMoment(2);
momentYaw = stiffnessMoment - ctrl.attitudeKd .* (rotYaw.' * state.bodyRate(:));
desiredWrench = [forceYaw; momentYaw];

% --- stance force allocation ----------------------------------------------
stanceLegs = find(effectiveStance);
contactsWorld = plan.contactsWorld;
% Early-contacted legs commit their current measured position: use the
% planned target as the best available estimate of the new contact.
for leg = 1:4
    if effectiveStance(leg) && swingActive(leg)
        contactsWorld(leg, :) = plan.footholdTargetsWorld(leg, :);
    end
end
qpContacts = contactsWorld(stanceLegs, :);
[forcesYaw, qpInfo] = allocateWalkingStanceForces(qpContacts, desiredWrench, ...
    state.position(:), yaw, mu=ctrl.mu, maxNormalForce=ctrl.maxNormalForce, ...
    maxRollingForce=ctrl.maxRollingForce, activeSetIn=ctrl.activeSet);
ctrl.activeSet = qpInfo.activeSetOut;

% --- torque assembly -------------------------------------------------------
legMasses = struct('thigh', skeleton.legMasses.thigh, 'shin', skeleton.legMasses.shin, ...
    'wheelUnit', skeleton.legMasses.wheelUnit);
gravityTorque = legGravityTorque3D(state.jointPosition, legMasses, linkLength, gravity);
legKin = jointToLeg3D(state.jointPosition, state.jointVelocity, linkLength);

qDes = state.jointPosition;
qdDes = zeros(4, 3);
kpOut = zeros(4, 3);
kdOut = zeros(4, 3);
tauFF = zeros(4, 3);
swingFootWorld = zeros(4, 3);
swingFootVelWorld = zeros(4, 3);

for leg = 1:4
    if effectiveStance(leg)
        row = find(stanceLegs == leg, 1);
        fYaw = forcesYaw(row, :).';
        fWorld = rotYaw * fYaw;
        % Joint torques that realize the ground reaction: the foot pushes on
        % the ground with the negative of the reaction force.
        fBody = rotBody.' * (-fWorld);
        tau = legKin.jacobian(:, :, leg).' * fBody + gravityTorque(leg, :).';
        qDes(leg, :) = state.jointPosition(leg, :);
        kpOut(leg, :) = ctrl.stanceKpJoint;
        kdOut(leg, :) = ctrl.stanceKdJoint;
        tauFF(leg, :) = tau.';
    else
        % Swing: Bezier path from liftoff to the planned touchdown.
        liftoff = plan.swingLiftoffWorld(leg, :);
        touchdown = plan.footholdTargetsWorld(leg, :);
        touchdown(3) = touchdown(3) - ctrl.probeDepth(leg);
        swingDuration = (1.0 - plan.gait.dutyFactor) * plan.gait.cyclePeriod;
        apexHeight = max(plan.stepHeight, ctrl.stepHeightClearance);
        progress = plan.swingProgress(leg);
        [footWorld, footVelWorld, ~] = bezierSwingTrajectory(liftoff, touchdown, ...
            apexHeight, progress, swingDuration);
        swingFootWorld(leg, :) = footWorld.';
        swingFootVelWorld(leg, :) = footVelWorld.';
        % Convert to the hip-centered body frame: wheel center offset above
        % the contact surface, hip translated and rotated with the body.
        footWorldCenter = footWorld + [0.0; 0.0; g.wheelRadius];
        hipWorld = state.position(:) + rotBody * [g.hipPositions(leg, 1:2), 0.0].';
        footHip = rotBody.' * (footWorldCenter - hipWorld);
        qTarget = legInverseKinematics3D(footHip(:).', linkLength, elbowSigns(leg));
        qDes(leg, :) = qTarget;
        qdDes(leg, :) = 0.0;
        kpOut(leg, :) = ctrl.swingKpJoint;
        kdOut(leg, :) = ctrl.swingKdJoint;
        tauFF(leg, :) = gravityTorque(leg, :);
    end
end

cmd = struct();
cmd.qDes = qDes;
cmd.qdDes = qdDes;
cmd.kp = kpOut;
cmd.kd = kdOut;
cmd.tauFF = tauFF;
cmd.wheelSpeedCmd = zeros(4, 1);
cmd.wheelSpeedKp = zeros(4, 1);
cmd.wheelTorqueFF = zeros(4, 1);

info = struct();
info.desiredWrench = desiredWrench;
info.wrenchError = qpInfo.wrenchError;
info.qpExitflag = qpInfo.exitflag;
info.effectiveStance = effectiveStance;
info.forcesYaw = forcesYaw;
info.stanceLegs = stanceLegs;
info.swingFootWorld = swingFootWorld;
info.swingFootVelWorld = swingFootVelWorld;
info.earlyContactCount = size(ctrl.earlyContactEvents, 1);
info.lateContactCount = size(ctrl.lateContactEvents, 1);
end

function angle = wrapToPiLocal(angle)
angle = mod(angle + pi, 2 * pi) - pi;
end
