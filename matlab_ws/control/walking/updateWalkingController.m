function [ctrl, torqueCmd, logOut] = updateWalkingController(ctrl, est, meas, dt)
%UPDATEWALKINGCONTROLLER One 1 kHz tick of the walking integration controller.
%   CTRL is the state of initWalkingControllerState. EST carries the walking
%   estimator output consumed through the estimator interface: position,
%   velocity, euler, footWorld (4x3), contactBinary, contactProbability.
%   MEAS is the unpacked measurement vector of slUnpackFrameMeasurement3D.
%   The controller never reads plant truth (C-02).
%
%   The tick sequences the multi-rate stack of the mode interface
%   specification: the planner ticks at its decimated rate, the force
%   allocation at its own, and the MIT-mode torque evaluation every tick.
%   Between fast ticks the MIT command of the last force tick is held.
%
%   Stage 3 closes the planner loop with measured contacts: committed
%   stance contacts are reconciled toward the estimated foot positions so
%   support polygons, stability targets, and swing liftoffs reflect the
%   actual landing positions instead of the open-loop plan.

if nargin < 4 || isempty(dt)
    dt = ctrl.dtTick;
end

vec = ctrl.scenarioVector;
modes = tachikomaModeConstants();
ctrl.time = ctrl.time + dt;
ctrl.tick = ctrl.tick + 1;
t = ctrl.time;

% --- supervisory command profile ----------------------------------------------
profile = tachikomaWalkingCommandProfile(t, vec);
% Reference shaping (issue #53): the outer loop commands pose steps, but the
% inner force layer tracks a first-order-shaped reference. Step inputs reach
% the plant as physically consistent finite-rate motions — instantaneous
% attitude steps are not trackable by a quasi-statically supported body, and
% the unshaped step excites the internal-force circulation of the locked-wheel
% stance. The shaping time constant is small against the 2 s GA1 settling
% allowance, so the shaped reference still measures as a step response.
poseTarget = profile.poseCommand(:);
shapeTau = 0.35;
shapeAlpha = min(dt / shapeTau, 1.0);
ctrl.poseReference = ctrl.poseReference + shapeAlpha * (poseTarget - ctrl.poseReference);
ctrl.walkingActiveCache = profile.walkingActive;

% --- wheel odometry (encoder integration for the position lock) -----------------
ctrl.wheelTheta = ctrl.wheelTheta + meas.wheelSpeed(:) * dt;

% --- attitude ESTOP guard ---------------------------------------------------------
attitudeOver = max(abs(est.euler(1)), abs(est.euler(2))) > ctrl.estopAttitudeLimit;
estopRequest = attitudeOver && ctrl.time > 0.5;
command = struct('modeRequest', round(profile.modeRequest), 'estop', estopRequest);
estStatus = struct('postureStable', ~attitudeOver);
[ctrl.supervisor, ~] = updateTachikomaModeManager(ctrl.supervisor, command, estStatus, dt);
ctrl.estopActive = ctrl.supervisor.mode == modes.estop;

walkModes = [modes.walkStanding, modes.walkWalking, modes.walkGaitBlend];
inWalkMode = any(ctrl.supervisor.mode == walkModes);

% --- planner tick -------------------------------------------------------------------
ctrl.swingStartEvents = false(4, 1);
ctrl.swingEndEvents = false(4, 1);
if mod(ctrl.tick - 1, ctrl.plannerDecimation) == 0
    plannerDt = ctrl.plannerDecimation * dt;
    input = struct();
    if inWalkMode
        input.velocityCommand = profile.bodyVelocityCommand;
        input.walking = profile.walkingActive || norm(profile.bodyVelocityCommand) > 0.0;
    else
        input.velocityCommand = [0.0; 0.0; 0.0];
        input.walking = false;
    end
    input.terrainFeatures = [];
    input.measuredXY = est.position(1:2);
    [ctrl.planner, planOut] = updateWalkingPlanner(ctrl.planner, input, plannerDt);
    ctrl.swingStartEvents = planOut.events.swingStart;
    ctrl.swingEndEvents = planOut.events.swingEnd;
    ctrl.gaitInfoCache = struct('scheduledContact', planOut.scheduledContact, ...
        'swingProgress', planOut.swingProgress, 'timeToSwingEnd', planOut.timeToSwingEnd, ...
        'timeToSwingStart', planOut.timeToSwingStart);
end

% --- contact reconciliation: close the planner loop with measured contacts ----------
if ctrl.useMeasuredContacts
    % The estimator foot state is the wheel-center position (encoder FK);
    % planner contacts are ground contact points, one wheel radius lower.
    radiusOffset = [0.0, 0.0, ctrl.skeleton.geometry.wheelRadius];
    for leg = 1:4
        if ~ctrl.planner.swingActive(leg) && est.contactBinary(leg)
            ctrl.planner.contactsWorld(leg, :) = est.footWorld(leg, :) - radiusOffset;
            ctrl.planner.footholdTargets(leg, :) = est.footWorld(leg, :) - radiusOffset;
        end
    end
end
ctrl.supportMargin = ctrl.planner.supportMargin;

% --- force allocation tick ------------------------------------------------------------
if mod(ctrl.tick - 1, ctrl.forceDecimation) == 0
    forceDt = ctrl.forceDecimation * dt;
    state = struct();
    state.position = est.position(:);
    state.velocity = est.velocity(:);
    state.euler = est.euler(:);
    state.bodyRate = meas.imuGyro(:);
    state.jointPosition = meas.jointPosition;
    state.jointVelocity = meas.jointVelocity;
    state.measuredContact = est.contactBinary(:);

    plan = walkingPlanFromPlannerState(ctrl.planner);
    plan.rollReference = ctrl.poseReference(1);
    plan.pitchReference = ctrl.poseReference(2);
    plan.bodyRefZ = ctrl.poseReference(3);
    % Pitch-shift coupling (issue #53 GA1 feasibility): holding a deep pitch
    % with the feet fixed is statically infeasible unless the body translates
    % — pitching nose-down must shift the hip forward over the compressed
    % front leg or the hip-pitch joint hits its +45 deg limit (FR-02 section 5
    % joint limits). The horizontal position reference therefore moves with
    % the pitch reference as a feedforward accommodation; feedback position
    % control still holds against drift.
    if ctrl.pitchShiftCoupling ~= 0.0
        plan.bodyRefXY(1) = plan.bodyRefXY(1) - ctrl.pitchShiftCoupling * sin(ctrl.poseReference(2));
    end

    [ctrl.forceCtrl, mitCmd, info] = updateWalkingForceController(ctrl.forceCtrl, state, plan, forceDt);
    ctrl.mitHeld.qDes = mitCmd.qDes;
    ctrl.mitHeld.qdDes = mitCmd.qdDes;
    ctrl.mitHeld.kp = mitCmd.kp;
    ctrl.mitHeld.kd = mitCmd.kd;
    ctrl.mitHeld.tauFF = mitCmd.tauFF;
    ctrl.qpExitflag = info.qpExitflag;
    ctrl.wrenchErrorNorm = norm(info.wrenchError);
    ctrl.earlyContactCount = info.earlyContactCount;
    ctrl.lateContactCount = info.lateContactCount;
    forcesYawFull = zeros(4, 3);
    for k = 1:numel(info.stanceLegs)
        forcesYawFull(info.stanceLegs(k), :) = info.forcesYaw(k, :);
    end
    ctrl.forcesYawCache = forcesYawFull;
end

% --- MIT torque evaluation at the tick rate ----------------------------------------------
mit = ctrl.mitHeld;
torqueCmd = tachikomaMitBusToTorqueCommand(mit, meas.jointPosition, meas.jointVelocity, meas.wheelSpeed(:));

% --- wheel hold: speed servo before the lock, position PID after ----------------------------
wheelTorque = zeros(4, 1);
if profile.wheelLockRequest
    if ~ctrl.wheelLockEngaged
        ctrl.wheelThetaRef = ctrl.wheelTheta;
        ctrl.wheelLockIntegral = zeros(4, 1);
        ctrl.wheelLockEngaged = true;
    end
    kpL = vec(25);
    kdL = vec(26);
    kiL = vec(27);
    integralLimit = vec(43);
    % While a leg swings, its wheel position reference tracks the current
    % angle, so the lock re-engages at the touchdown position instead of
    % dragging the foot back toward the liftoff position.
    for leg = 1:4
        if ctrl.planner.swingActive(leg)
            ctrl.wheelThetaRef(leg) = ctrl.wheelTheta(leg);
            ctrl.wheelLockIntegral(leg) = 0.0;
        end
    end
    err = ctrl.wheelThetaRef - ctrl.wheelTheta;
    ctrl.wheelLockIntegral = ctrl.wheelLockIntegral + err * dt;
    if kiL > 0.0
        integralCap = integralLimit / kiL;
        ctrl.wheelLockIntegral = min(max(ctrl.wheelLockIntegral, -integralCap), integralCap);
    end
    wheelTorque = kpL .* err - kdL .* meas.wheelSpeed(:) + kiL .* ctrl.wheelLockIntegral;
else
    wheelTorque = vec(28) .* (0.0 - meas.wheelSpeed(:));
end
torqueCmd.wheelTorqueCmd = wheelTorque;

% --- ESTOP: zero effort on every actuator ---------------------------------------------------
if ctrl.estopActive
    torqueCmd.hipRollTorqueCmd = zeros(4, 1);
    torqueCmd.hipPitchTorqueCmd = zeros(4, 1);
    torqueCmd.kneeTorqueCmd = zeros(4, 1);
    torqueCmd.wheelTorqueCmd = zeros(4, 1);
end

% --- logging -----------------------------------------------------------------------------------
logOut = struct();
logOut.time = t;
logOut.mode = ctrl.supervisor.mode;
logOut.estopActive = ctrl.estopActive;
logOut.poseReference = ctrl.poseReference;
logOut.bodyVelocityCommand = profile.bodyVelocityCommand;
logOut.walkingActive = profile.walkingActive;
logOut.wheelLockEngaged = ctrl.wheelLockEngaged;
logOut.supportMargin = min(max(ctrl.supportMargin, -1.0), 1.0);
logOut.qpExitflag = ctrl.qpExitflag;
logOut.wrenchErrorNorm = ctrl.wrenchErrorNorm;
logOut.earlyContactCount = ctrl.earlyContactCount;
logOut.lateContactCount = ctrl.lateContactCount;
logOut.swingStartEvents = ctrl.swingStartEvents;
logOut.swingEndEvents = ctrl.swingEndEvents;
logOut.gaitInfo = ctrl.gaitInfoCache;
logOut.forcesYaw = ctrl.forcesYawCache;
logOut.plannerYaw = ctrl.planner.yaw;
logOut.bodyRefXY = ctrl.planner.bodyRefXY;
logOut.bodyRefZ = ctrl.poseReference(3);
logOut.swingActive = ctrl.planner.swingActive;
logOut.wheelTorque = wheelTorque;
end
