function cp = tachikomaControllerParams(variant)
%TACHIKOMACONTROLLERPARAMS Tunable parameters for the step-jump controller.
%   cp = TACHIKOMACONTROLLERPARAMS() returns the nominal gains used by the
%   reduced-order frame plant (Stage 1 MIL). TACHIKOMACONTROLLERPARAMS(
%   'multibody') returns the current planar-multibody design. The variants
%   'multibody_baseline' and 'multibody_wip' keep the Stage-3 reset point and
%   the pre-replan exploratory settings available for comparison.

if nargin < 1 || isempty(variant)
    variant = 'frame';
end

% Mode enumeration.
cp.modeDrive = 1;
cp.modeCrouch = 2;
cp.modeBoost = 3;
cp.modeFlight = 4;
cp.modeLand = 5;
cp.modeFinish = 6;
cp.modeFault = 7;

% Mission and longitudinal motion.
cp.vDrive = 1.8;             % m/s
cp.vJump = 1.55;             % m/s
cp.vLand = 0.7;              % m/s
cp.vLandFinal = cp.vLand;      % m/s after the initial touchdown hold
cp.landSpeedHoldTime = Inf;    % s; Inf preserves the legacy landing speed target
cp.flightSpeedTarget = 0.0;    % m/s, horizontal speed target during flight
cp.triggerDist = 0.70;       % m, measured forward of the body-mounted sensor
cp.useEdgeTimeTrigger = false;
cp.useMassScaleCompensation = true;
cp.massScaleCompensationGain = 1.0;
cp.massScalePitchCompensationGain = 1.0;
cp.massScaleCompensationGainHeavy = 0.0;
cp.massScalePitchCompensationGainHeavy = 0.0;
cp.massScaleCompensationDeadband = 0.05;
cp.triggerEdgeTime = 0.50;
cp.triggerPitchRateTimeGain = 0.04;
cp.wheelKp = 18.0;           % N per (m/s), total traction gain
cp.wheelKi = 0.0;            % N per integrated (m/s), total traction gain
cp.wheelIntMax = 0.0;        % m, integral-state limit
cp.wheelCoulombForceTotal = 0.0;  % N, driven-wheel Coulomb loss total
cp.wheelViscousForceTotal = 0.0;  % N per (m/s), driven-wheel viscous loss total
cp.wheelFrictionFFGain = 0.0;     % feedforward fraction of modeled wheel loss
cp.wheelLossScaleDeadband = 0.05; % friction adaptation deadband around nominal
cp.wheelLossEstimateMinTime = 0.50; % s, initial calibration/settling time before friction estimation
cp.useJumpRobustnessAdaptation = true; % schedule jump parameters from online mass/friction estimates
cp.frictionAdaptLowScale = 0.50;      % full low-friction adaptation at this estimated loss scale
cp.frictionAdaptHighScale = 2.00;     % full high-friction adaptation at this estimated loss scale
cp.boostRearSwingFFLowFriction = -420.0; % N, low-friction rear swing feedforward target
cp.yawKdLowFriction = 3.0;            % N m s/rad, low-friction yaw damping target
cp.rollKdLowFriction = 16.0;           % N m s/rad, low-friction roll damping target
cp.rollLateralKpLowFriction = 20.0;    % N/rad, low-friction lateral roll stiffness target
cp.lateralVelocityDampingLowFriction = 40.0; % N per (m/s), low-friction lateral velocity damping target
cp.vJumpLowFriction = 1.10;            % m/s, low-friction jump speed target
cp.jumpWheelForceMaxHighFriction = 0.0;  % N, high-friction boost traction cap target
cp.boostFrontSwingFFHighFriction = 15.0; % N, high-friction front swing feedforward target
cp.vJumpHighFriction = 1.20;          % m/s, high-friction jump speed target
cp.vLandHighFriction = 1.00;          % m/s, high-friction initial landing speed target
cp.landAbsorbLenLowFriction = 0.24;   % m, low-friction landing absorption target
cp.landAbsorbTimeLowFriction = 0.01;  % s, low-friction absorption-reference shaping time
cp.landAbsorbTimeLightMass = 0.01;    % s, light-mass absorption-reference shaping time
cp.landAbsorbLenHighFriction = 0.31;  % m, high-friction landing absorption target
cp.landAbsorbLenHeavyMass = 0.285;    % m, heavy-mass landing absorption target
cp.vJumpHeavyMass = 1.10;             % m/s, heavy-mass jump speed target
cp.heavyMassAdaptFullScale = 1.10;    % full heavy-mass landing adaptation at this mass scale
cp.lightMassAdaptFullScale = 0.90;    % full light-mass landing adaptation at this mass scale
cp.vDesAccelMax = Inf;       % m/s^2, positive speed-reference rate limit
cp.vDesDecelMax = Inf;       % m/s^2, negative speed-reference rate limit
cp.useWorldAlignedStanceFeet = false;
cp.landFootHoldFrontMix = 0.0;
cp.landFootHoldRearMix = 0.0;
cp.stanceWorldAlignMax = 0.12; % m
cp.useWorldAlignedLandFeet = false;
cp.landLenRecoverStart = 0.0;   % m; <= min length disables recovery
cp.landLenRecoverFootGain = 0.0; % forward foot offset per metre of length shortage
cp.landLenRecoverFootMax = 0.0;  % m
cp.lateralVelocityDamping = 0.0; % N per (m/s), lateral velocity feedback in contact
cp.hipRollLateralVelocityGain = 0.0; % rad per (m/s), capture-style lateral foot placement
cp.hipRollAngleRefMax = 0.20;    % rad
cp.wheelForceTotalMax = 44;  % N
cp.wheelPitchMomentFF = 0.0; % fraction of z*fwTotal feedforwarded to stance bias
cp.wheelPitchFFMax = 0.0;    % N m, cap on the traction-moment feedforward
cp.jumpWheelForceMax = 44;   % N, traction cap during crouch/boost

% Stance height and pitch control.
cp.zCrouch = 0.224;          % m body height target at deepest crouch
cp.crouchPitchTarget = 0.0;  % rad, pitch target while crouching
cp.crouchTime = 0.19;        % s
cp.crouchTimeout = 0.29;     % s
cp.heightKp = 130.0;         % 1/s^2 equivalent acceleration gain
cp.heightKd = 18.0;          % 1/s equivalent damping gain
cp.pitchKp = 7.0;            % N m/rad desired moment gain
cp.pitchKd = 1.0;            % N m s/rad
cp.azMinDrive = -8.0;        % m/s^2
cp.azMaxDrive = 18.0;        % m/s^2
cp.azMinCrouch = -7.0;
cp.azMaxCrouch = 24.0;
cp.azMinLand = -8.0;
cp.azMaxLand = 26.0;

% Boost control.
cp.vLiftTarget = 3.40;       % m/s estimated vertical velocity target
cp.boostKv = 80.0;           % acceleration gain per velocity error
cp.boostAzMin = 2.0;         % m/s^2
cp.boostAzMax = 45.0;        % m/s^2
cp.boostTimeout = 0.25;      % s
cp.boostPitchTarget = 0.0;   % rad
cp.boostPitchKp = 7.0;       % N m/rad desired moment gain during boost
cp.boostPitchKd = 1.0;       % N m s/rad angular-rate feedback during boost
cp.boostMinFrontFrac = 0.0;  % minimum front-leg force share during boost
cp.boostMaxImbalance = 1.0;  % max |pf-pr| as a fraction of total force
cp.boostLenSyncKp = 0.0;     % N/m, front/rear extension-progress correction
cp.boostLenSyncKd = 0.0;     % N s/m, front/rear extension-rate correction
cp.boostSyncMaxFrac = 1.0;   % cap on sync bias as a fraction of total force
cp.jumpFootBackFront = 0.0;  % m, front foot-behind-hip target during crouch/boost
cp.jumpFootBackRear = 0.0;   % m, rear foot-behind-hip target during crouch/boost
cp.boostFrontSwingOmegaK = 0.0; % N/(rad/s), angular-momentum feedback through front horizontal foot force
cp.boostRearSwingOmegaK = 0.0;  % N/(rad/s), angular-momentum feedback through rear horizontal foot force
cp.boostFrontSwingFF = 0.0;     % N, feedforward front horizontal foot force during boost
cp.boostRearSwingFF = 0.0;      % N, feedforward rear horizontal foot force during boost
cp.boostSwingOmegaForceMax = 50.0; % N, saturation for angular-momentum swing-force feedback
cp.flightFrontSwingOmegaK = 0.0; % N/(rad/s), flight attitude coupling through front leg swing
cp.flightRearSwingOmegaK = 0.0;  % N/(rad/s), flight attitude coupling through rear leg swing

% Flight leg kinematics.
cp.flightRetractLen = 0.232; % m
cp.flightLandLen = 0.320;    % m
cp.flightRetractTime = 0.10; % s
cp.flightExtendEndTime = 0.30; % s
cp.minFlightTime = 0.12;     % s
cp.flightFootForward = 0.085; % m, body-relative forward target after rise
cp.flightFootForwardRear = 0.085; % m, rear-foot forward target after rise
cp.flightFootHoldTime = 0.10;  % s before forward foot swing starts
cp.flightFootForwardEndTime = 0.26; % s when forward foot swing completes
cp.lenKpFlight = 110.0;      % N/m
cp.lenKdFlight = 12.0;       % N s/m
cp.useFlightProfileRate = false; % true tracks flight profile rates in damping terms

% Landing and finish.
cp.landAbsorbTime = 0.14;    % s
cp.landAbsorbLen = 0.285;    % m body height above upper terrain
cp.landEntryHeightMargin = 0.08; % m, landing reference may start this far above nominal height
cp.landFootBlendTime = 0.55; % s, touchdown foot-hold to hip-centered blend time
cp.useLandRearEdgeHold = false;
cp.landRearEdgeClearance = 0.02;
cp.landRearEdgeBlendDistance = 0.15;
cp.landSettleTime = 0.8;     % s
cp.landPitchTarget = 0.0;    % rad
cp.landPitchKp = cp.pitchKp;  % N m/rad, pitch stiffness during LAND
cp.landPitchKd = 1.0;        % N m s/rad, pitch damping during LAND
cp.singleFrontKp = 0.0;      % 1/rad, front-only contact force backoff
cp.singleFrontKd = 0.0;      % s/rad
cp.singleRearKp = 0.0;       % 1/rad, rear-only contact force backoff
cp.singleRearKd = 0.0;       % s/rad

% Horizontal leg positioning.
cp.swingKpStance = 85.0;     % N/m per leg pair
cp.swingKdStance = 12.0;     % N s/m per leg pair
cp.swingKpFlight = 170.0;
cp.swingKdFlight = 22.0;
cp.flightSwingOmegaHoldTime = Inf; % s, default keeps planar constant-gain behavior
cp.flightSwingOmegaFadeTime = 0.0; % s, cosine fade after the hold time

% Fault thresholds using estimated quantities.
cp.maxAbsPitch = 0.65;       % rad
cp.maxAbsHeightError = 0.35; % m

switch lower(string(variant))
    case "frame"
        % Nominal reduced-order MIL parameters.
    case "multibody"
        cp = applyMultibodyPhysicalConstraints(cp);
        cp = applyMultibodyBaselineTakeoff(cp);
        cp = applyMultibodyStage3Design(cp);
    case "multibody_baseline"
        cp = applyMultibodyPhysicalConstraints(cp);
        cp = applyMultibodyBaselineTakeoff(cp);
    case "multibody_wip"
        cp = applyMultibodyPhysicalConstraints(cp);
        cp = applyMultibodyWipTakeoff(cp);
    otherwise
        error('tachikomaControllerParams:unknownVariant', ...
            'Unknown controller parameter variant %s.', variant);
end

% Experiment-only parameter override hook. Production variants are fully
% specified above; the override mechanism exists so bench sweeps can vary one
% parameter at a time without editing this file between simulations.
overrides = tachikomaControllerParamOverrides();
names = fieldnames(overrides);
for k = 1:numel(names)
    if isfield(cp, names{k})
        cp.(names{k}) = overrides.(names{k});
    end
end
end

function cp = applyMultibodyPhysicalConstraints(cp)
% Wheel-drive and traction-pitch items forced by the physical multibody plant.
cp.wheelPitchMomentFF = 0.6;
cp.wheelPitchFFMax = 5.0;
cp.pitchKd = 3.0;
cp.vDrive = 1.15;
cp.wheelForceTotalMax = 80;
cp.wheelKp = 40.0;
cp.jumpWheelForceMax = 15.0;
end

function cp = applyMultibodyBaselineTakeoff(cp)
% S3-0 reset point: no exploratory takeoff/landing symptom patches.
cp.vJump = 1.10;
cp.triggerDist = 0.35;
cp.vLiftTarget = 3.40;
cp.boostAzMax = 45.0;
cp.azMaxCrouch = 24.0;
cp.boostPitchTarget = 0.0;
cp.boostPitchKp = cp.pitchKp;
cp.boostPitchKd = cp.pitchKd;
cp.boostMinFrontFrac = 0.0;
cp.boostMaxImbalance = 1.0;
cp.boostLenSyncKp = 0.0;
cp.boostLenSyncKd = 0.0;
cp.boostSyncMaxFrac = 1.0;
cp.jumpFootBackFront = 0.0;
cp.jumpFootBackRear = 0.0;
cp.crouchPitchTarget = 0.0;
cp.crouchTime = 0.19;
cp.crouchTimeout = 0.29;
cp.landPitchKd = 1.0;
cp.singleFrontKp = 0.0;
cp.singleFrontKd = 0.0;
cp.singleRearKp = 0.0;
cp.singleRearKd = 0.0;
cp.flightRetractLen = 0.232;
cp.flightRetractTime = 0.10;
cp.flightExtendEndTime = 0.30;
cp.flightFootForward = 0.085;
cp.flightLandLen = 0.320;
cp.swingKpFlight = 170.0;
cp.swingKdFlight = 22.0;
end

function cp = applyMultibodyStage3Design(cp)
% Stage-3 design values validated on the 0.40 m G2 seed gate.
cp.triggerDist = 0.50;
cp.vLiftTarget = 4.37;
cp.boostAzMax = 109.0;
cp.boostPitchKp = 0.0;
cp.boostPitchKd = -15.0;
cp.boostLenSyncKp = 1000.0;
cp.boostLenSyncKd = 200.0;
cp.boostMaxImbalance = 0.8;
cp.boostFrontSwingOmegaK = -96.25;
cp.boostRearSwingOmegaK = 110.55;
cp.boostFrontSwingFF = 0.0;
cp.boostRearSwingFF = -110.0;
cp.boostSwingOmegaForceMax = 1000.0;
cp.crouchPitchTarget = -0.13;
cp.jumpFootBackFront = -0.073;
cp.jumpFootBackRear = -0.095;
cp.jumpWheelForceMax = 37.0;
cp.wheelPitchMomentFF = 1.2;
cp.flightRetractLen = 0.215;
cp.flightRetractTime = 0.20;
cp.flightExtendEndTime = 0.44;
cp.flightFootForwardRear = 0.20;
cp.flightFrontSwingOmegaK = -5.0;
cp.flightRearSwingOmegaK = -5.0;
cp.azMaxLand = 16.0;
cp.landPitchKp = 20.0;
cp.landPitchKd = 6.0;
cp.singleFrontKp = 2.0;
cp.singleFrontKd = 0.5;
cp.singleRearKp = 4.0;
cp.singleRearKd = 1.0;
cp.vLand = 0.0;
cp.vLandFinal = cp.vLand;
end

function cp = applyMultibodyWipTakeoff(cp)
% Pre-replan exploratory values kept for A/B comparison (cc71e6c..6592694).
cp.vJump = 1.10;
cp.triggerDist = 0.35;
cp.vLiftTarget = 4.0;
cp.boostAzMax = 55.0;
cp.azMaxCrouch = 28.0;
cp.boostMinFrontFrac = 0.25;
cp.boostMaxImbalance = 0.10;
cp.boostPitchTarget = 0.0;
cp.jumpFootBackFront = -0.03;
cp.jumpFootBackRear = -0.03;
cp.crouchPitchTarget = -0.15;
cp.crouchTime = 0.42;
cp.crouchTimeout = 0.55;
cp.landPitchKd = 8.0;
cp.singleFrontKp = 6.0;
cp.singleFrontKd = 0.6;
cp.flightRetractLen = 0.225;
cp.flightRetractTime = 0.28;
cp.flightExtendEndTime = 0.44;
cp.flightFootForward = 0.03;
cp.flightLandLen = 0.30;
cp.swingKpFlight = 60.0;
cp.swingKdFlight = 15.0;
end
