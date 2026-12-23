function ctrl = initWalkingControllerState(scenarioVector, skeleton)
%INITWALKINGCONTROLLERSTATE State of the walking integration controller.
%   This is the closed-loop integration controller of issue #53: it composes
%   the walking planner (#50), the stance/swing force layer (#51), the
%   supervisory mode manager (#43), and the wheel position lock of the
%   walking mode (A0-3 / issue #45) into one stateful controller executed at
%   the 1 kHz torque-loop rate of the mode interface specification. The
%   walking estimator (#49) runs in a separate block of the harness; this
%   controller consumes its output through the estimator interface.
%
%   Rates follow the mode interface specification: planner 20-100 Hz, force
%   allocation 250-1000 Hz, MIT-mode torque evaluation 1 kHz. Scenario
%   overrides arrive through the packed vector of
%   tachikomaWalkingScenarioVector so the harness stays independent of base
%   workspace state inside parsim workers.

arguments
    scenarioVector (52, 1) double = tachikomaWalkingScenarioVector(struct())
    skeleton struct = tachikomaSkeletonParams()
end

vec = scenarioVector;

ctrl = struct();
ctrl.skeleton = skeleton;
ctrl.time = 0.0;
ctrl.tick = 0;

% --- rates -------------------------------------------------------------------
ctrl.dtTick = 0.001;
ctrl.plannerDecimation = max(1, round((1 / max(vec(30), 1.0)) / ctrl.dtTick));
ctrl.forceDecimation = max(1, round((1 / max(vec(31), 1.0)) / ctrl.dtTick));

% --- gait and planner ----------------------------------------------------------
overrides = struct();
if vec(15) > 0.0
    overrides.dutyFactor = vec(15);
end
if vec(16) > 0.0
    overrides.cyclePeriod = vec(16);
end
if vec(34) > 0.0
    overrides.strideLength = vec(34);
end
if vec(13) > 0.0
    overrides.stepHeight = vec(13);
end
if isempty(fieldnames(overrides))
    gait = tachikomaGaitParams('crawl');
else
    gait = tachikomaGaitParams('crawl', overrides);
end

if vec(51) > 0.0
    gait.yawRateFeedbackGain = gait.yawRateFeedbackGain * vec(51);
end
if vec(52) > 0.0
    gait.velocityFeedbackGain = gait.velocityFeedbackGain * vec(52);
end

plannerPairs = {'gait', gait, 'skeleton', skeleton, ...
    'bodyHeight', vec(14), 'initialYaw', deg2rad(vec(41))};
if vec(17) > 0.0
    plannerPairs = [plannerPairs, {'correctionGain', vec(17)}];
end
if vec(18) > 0.0
    plannerPairs = [plannerPairs, {'stabilityMargin', vec(18)}];
end
if vec(35) > 0.0
    plannerPairs = [plannerPairs, {'maxCorrectionSpeed', vec(35)}];
end
if vec(49) > 0.0
    plannerPairs = [plannerPairs, {'targetMarginScale', vec(49)}];
end
ctrl.planner = initWalkingPlanner(plannerPairs{:});

% --- force controller ----------------------------------------------------------
base = initWalkingForceController('skeleton', skeleton);
ctrlPairs = {};
posKp = base.positionKp * vec(19);
posKp(1:2) = posKp(1:2) * vec(48);
if vec(19) ~= 1.0 || vec(48) ~= 1.0
    ctrlPairs = [ctrlPairs, {'positionKp', posKp}];
end
ctrlPairs = appendScaled(ctrlPairs, 'positionKd', base.positionKd, vec(20));
ctrlPairs = appendScaled(ctrlPairs, 'attitudeKp', base.attitudeKp, vec(21));
ctrlPairs = appendScaled(ctrlPairs, 'attitudeKd', base.attitudeKd, vec(22));
ctrlPairs = appendScaled(ctrlPairs, 'attitudeKi', base.attitudeKi, vec(42));
ctrlPairs = appendScaled(ctrlPairs, 'swingKpJoint', base.swingKpJoint, vec(23));
ctrlPairs = appendScaled(ctrlPairs, 'swingKdJoint', base.swingKdJoint, vec(38));
ctrlPairs = appendScaled(ctrlPairs, 'stanceKdJoint', base.stanceKdJoint, vec(24));
if vec(36) > 0.0
    ctrlPairs = [ctrlPairs, {'mu', vec(36)}];
end
if vec(37) > 0.0
    ctrlPairs = [ctrlPairs, {'maxRollingForce', vec(37)}];
end
if vec(39) > 0.0
    ctrlPairs = [ctrlPairs, {'lateContactDescentRate', vec(39)}];
end
if vec(40) > 0.0
    ctrlPairs = [ctrlPairs, {'stepHeightClearance', vec(40)}];
end
ctrl.forceCtrl = initWalkingForceController('skeleton', skeleton, ctrlPairs{:});

% --- supervisor ------------------------------------------------------------------
ctrl.supervisor = initTachikomaModeManager(tachikomaModeConstants().stand);

% --- wheel lock ------------------------------------------------------------------
ctrl.wheelTheta = zeros(4, 1);
ctrl.wheelThetaRef = zeros(4, 1);
ctrl.wheelLockIntegral = zeros(4, 1);
ctrl.wheelLockEngaged = false;

% --- held MIT command (zero-effort initial) ----------------------------------------
q0 = nominalJointPositions3D(skeleton);
ctrl.mitHeld = struct();
ctrl.mitHeld.qDes = q0;
ctrl.mitHeld.qdDes = zeros(4, 3);
ctrl.mitHeld.kp = zeros(4, 3);
ctrl.mitHeld.kd = zeros(4, 3);
ctrl.mitHeld.tauFF = zeros(4, 3);
ctrl.mitHeld.wheelSpeedCmd = zeros(4, 1);
ctrl.mitHeld.wheelSpeedKp = zeros(4, 1);
ctrl.mitHeld.wheelTorqueFF = zeros(4, 1);

% --- cached cross-rate data --------------------------------------------------------
ctrl.gaitInfoCache = struct('scheduledContact', true(4, 1), ...
    'swingProgress', zeros(4, 1), 'timeToSwingEnd', zeros(4, 1), ...
    'timeToSwingStart', zeros(4, 1));
ctrl.swingProgressCache = zeros(4, 1);
ctrl.poseReference = [0.0; 0.0; vec(14)];
ctrl.estopActive = false;
ctrl.earlyContactCount = 0;
ctrl.lateContactCount = 0;
ctrl.qpExitflag = 1;
ctrl.wrenchErrorNorm = 0.0;
ctrl.supportMargin = Inf;
ctrl.swingStartEvents = false(4, 1);
ctrl.swingEndEvents = false(4, 1);
ctrl.modeRequestCache = 1.0;
ctrl.walkingActiveCache = false;
ctrl.forcesYawCache = zeros(4, 3);
ctrl.useMeasuredContacts = vec(29) > 0.5;
ctrl.pitchShiftCoupling = vec(46);
ctrl.estopAttitudeLimit = deg2rad(vec(32));
ctrl.commandRampTime = vec(33);
ctrl.scenarioVector = vec;
end

function pairs = appendScaled(pairs, name, baseValue, scale)
if scale ~= 1.0
    pairs = [pairs, {name, baseValue * scale}];
end
end
