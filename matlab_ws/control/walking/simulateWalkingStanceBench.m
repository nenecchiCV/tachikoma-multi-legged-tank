function [benchLog, finalState] = simulateWalkingStanceBench(options)
%SIMULATEWALKINGSTANCEBENCH Centroidal dynamic bench of the walking force layer.
%   Four feet are pinned in world stance; the body is a free rigid mass whose
%   motion follows the net wrench of the QP-allocated ground reactions under
%   perfect torque actuation. Joint states are reconstructed kinematically
%   from the body pose at every tick, so the gravity feedforward and Jacobian
%   chains see consistent data. This bench validates the wrench-PD plus QP
%   allocation loop of issue #51 in isolation: pose step tracking, constraint
%   satisfaction, and torque-chain sign conventions. It is not a contact
%   dynamics simulation; swing execution and slip are out of scope here.

arguments
    options.duration (1, 1) double = 4.0
    options.dt (1, 1) double = 0.002
    options.mass (1, 1) double = 7.92
    options.inertia (3, 1) double = [0.12; 0.20; 0.25]
    options.poseStep struct = struct('height', 0.34, 'roll', 0.0, 'pitch', 0.0)
    options.stepTime (1, 1) double = 0.5
    options.controller struct = struct()
    options.initialPosition (3, 1) double = [0.0; 0.0; 0.34]
end

skeleton = tachikomaSkeletonParams();
g = skeleton.geometry;
gravity = 9.80665;

controllerPairs = struct2cellPairs(options.controller);
ctrl = initWalkingForceController(controllerPairs{:});

% Feet pinned at the nominal gait-ready formation.
contactsWorld = zeros(4, 3);
for leg = 1:4
    contactsWorld(leg, :) = [g.hipPositions(leg, 1:2), 0.0];
end

% A fixed "plan" emulating the planner output while standing: all feet in
% stance, reference at the commanded pose.
plan = struct();
plan.swingActive = false(4, 1);
plan.contactsWorld = contactsWorld;
plan.footholdTargetsWorld = contactsWorld;
plan.swingLiftoffWorld = contactsWorld;
plan.swingProgress = zeros(4, 1);
plan.bodyRefVelXY = [0.0; 0.0];
plan.yaw = 0.0;
plan.time = 0.0;
plan.gait = tachikomaGaitParams('stand');
plan.stepHeight = 0.0;

n = round(options.duration / options.dt);
position = options.initialPosition(:);
velocity = zeros(3, 1);
euler = zeros(3, 1);
omega = zeros(3, 1);
jointPosition = zeros(4, 3);
jointVelocity = zeros(4, 3);

benchLog = struct();
benchLog.time = zeros(n, 1);
benchLog.position = zeros(n, 3);
benchLog.euler = zeros(n, 3);
benchLog.velocity = zeros(n, 3);
benchLog.heightError = zeros(n, 1);
benchLog.rollDeg = zeros(n, 1);
benchLog.pitchDeg = zeros(n, 1);
benchLog.minNormalForce = zeros(n, 1);
benchLog.maxRollingForce = zeros(n, 1);
benchLog.maxFrictionRatio = zeros(n, 1);
benchLog.wrenchErrorNorm = zeros(n, 1);
benchLog.maxTorque = zeros(n, 1);

elbowSigns = [1.0; 1.0; -1.0; -1.0];
inertiaDiag = options.inertia(:);
previousJointPosition = jointPosition;

for k = 1:n
    t = (k - 1) * options.dt;
    % Kinematic reconstruction of the joint state from the body pose.
    rotBody = eulerToRotationMatrix3D(euler);
    for leg = 1:4
        hipWorld = position + rotBody * [g.hipPositions(leg, 1:2), 0.0].';
        footCenterWorld = contactsWorld(leg, :).' + [0.0; 0.0; g.wheelRadius];
        footHip = rotBody.' * (footCenterWorld - hipWorld);
        jointPosition(leg, :) = legInverseKinematics3D(footHip(:).', g.thighLength, elbowSigns(leg));
    end
    jointVelocity = (jointPosition - previousJointPosition) / options.dt;
    previousJointPosition = jointPosition;

    % Pose reference step.
    if t >= options.stepTime
        plan.bodyRefZ = options.poseStep.height;
        plan.rollReference = options.poseStep.roll;
        plan.pitchReference = options.poseStep.pitch;
    else
        plan.bodyRefZ = options.initialPosition(3);
        plan.rollReference = 0.0;
        plan.pitchReference = 0.0;
    end
    plan.bodyRefXY = [0.0; 0.0];
    plan.time = t;

    state = struct();
    state.position = position;
    state.velocity = velocity;
    state.euler = euler;
    state.bodyRate = omega;
    state.jointPosition = jointPosition;
    state.jointVelocity = jointVelocity;
    state.measuredContact = true(4, 1);

    [ctrl, cmd, info] = updateWalkingForceController(ctrl, state, plan, options.dt); %#ok<ASGLU>

    % Centroidal dynamics: the allocated ground reactions act on the body at
    % the contact points. Perfect-actuation assumption per the bench scope.
    netForce = [0.0; 0.0; -options.mass * gravity];
    netMoment = zeros(3, 1);
    for row = 1:numel(info.stanceLegs)
        leg = info.stanceLegs(row);
        fYaw = info.forcesYaw(row, :).';
        cy = cos(euler(3));
        sy = sin(euler(3));
        fWorld = [cy, -sy, 0.0; sy, cy, 0.0; 0.0, 0.0, 1.0] * fYaw;
        r = contactsWorld(leg, :).' - position;
        netForce = netForce + fWorld;
        netMoment = netMoment + cross(r, fWorld);
    end
    acceleration = netForce / options.mass;
    velocity = velocity + acceleration * options.dt;
    position = position + velocity * options.dt;
    omegaDot = netMoment ./ inertiaDiag;
    omega = omega + omegaDot * options.dt;
    euler = euler + omega * options.dt;

    % Attitude reference torque channels: apply the PD moment directly
    % through the same wrench. (Already included via desiredWrench moments.)

    benchLog.time(k) = t;
    benchLog.position(k, :) = position.';
    benchLog.euler(k, :) = euler.';
    benchLog.velocity(k, :) = velocity.';
    benchLog.heightError(k) = position(3) - plan.bodyRefZ;
    benchLog.rollDeg(k) = rad2deg(euler(1));
    benchLog.pitchDeg(k) = rad2deg(euler(2));
    benchLog.minNormalForce(k) = min(info.forcesYaw(:, 3));
    rolling = abs(info.forcesYaw(:, 1));
    benchLog.maxRollingForce(k) = max(rolling);
    frictionRatio = hypot(info.forcesYaw(:, 1), info.forcesYaw(:, 2)) ./ max(info.forcesYaw(:, 3), 1e-9);
    benchLog.maxFrictionRatio(k) = max(frictionRatio);
    benchLog.wrenchErrorNorm(k) = norm(info.wrenchError);
    benchLog.maxTorque(k) = max(abs(cmd.tauFF), [], 'all');
end

finalState = struct('position', position, 'velocity', velocity, 'euler', euler, 'omega', omega);
end

function pairs = struct2cellPairs(s)
pairs = {};
names = fieldnames(s);
for k = 1:numel(names)
    pairs = [pairs, {names{k}, s.(names{k})}]; %#ok<AGROW>
end
end
