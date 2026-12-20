function cp = tachikomaController4LegParams(variant)
%TACHIKOMACONTROLLER4LEGPARAMS Planar jump gains plus 4-leg distribution gains.

if nargin < 1 || isempty(variant)
    variant = 'multibody';
end
cp = tachikomaControllerParams(variant);

% Roll moment is generated as a left/right difference in vertical leg force.
cp.rollKp = 18.0;             % N m/rad desired restorative roll moment
cp.rollKd = 3.0;              % N m s/rad
cp.rollMomentMax = 8.0;       % N m
cp.rollForceBiasMaxFrac = 0.45; % max per-pair left/right bias as fraction of pair force
cp.rollLateralKp = 0.0;       % N/rad lateral foot-force roll feedback
cp.rollLateralKd = 0.0;       % N s/rad lateral foot-force roll damping
cp.rollLateralForceMax = 0.0; % N, total lateral foot-force magnitude
skeleton = tachikomaSkeletonParams();
cp.hipY = skeleton.geometry.hipY; % m, left/right hip lateral offset
wheelAct = qddActuatorParams('RepeatMax24-27Hub');
wheelRadius = skeleton.geometry.wheelRadius;
cp.wheelCoulombForceTotal = 4 * wheelAct.coulombFriction / wheelRadius;
cp.wheelViscousForceTotal = 4 * wheelAct.viscousFriction / wheelRadius^2;
cp.wheelFrictionFFGain = 0.70;
cp.wheelKi = 90.0;
cp.wheelIntMax = 0.60;
cp.vDesAccelMax = 1.0;
cp.vDesDecelMax = 1.0;
cp.driveProfileEnable = false;
cp.driveProfileTime = [0.0, 1.0, 2.0, 3.0];
cp.driveProfileSpeed = [0.0, cp.vDrive, cp.vDrive, 0.0];
cp.wheelDrivenMask = true(4, 1);
cp.driveHeight = 0.0;        % m; <= 0 keeps the nominal leg height
cp.driveHeightRampTime = 1.0; % s, cosine transition from nominal drive height
cp.driveFootOffsetFront = 0.0; % m, body-relative forward foot offset in DRIVE
cp.driveFootOffsetRear = 0.0;  % m, body-relative forward foot offset in DRIVE
cp.useWorldAlignedStanceFeet = true;
cp.useRealArmPitchDistribution = true;

% Stage-5 3-D jump tuning. These values are intentionally applied only to
% the independent-four-leg controller; the planar Stage-3 regression keeps
% its validated parameter set in tachikomaControllerParams.
cp.vJump = 1.0;                  % m/s, nominal approach speed; low friction/heavy mass adapt upward
cp.zCrouch = 0.26;
cp.crouchPitchTarget = 0.30;
cp.jumpFootBackFront = -0.03;
cp.jumpFootBackRear = -0.04;
cp.boostRearSwingFF = -460.0;
cp.pitchKd = 8.0;
cp.boostLenSyncKp = 8000.0;
cp.boostLenSyncKd = 1600.0;
cp.flightRetractLen = 0.215;
cp.flightFootForward = 0.05;
cp.flightLandLen = 0.34;
cp.useFlightProfileRate = true;
cp.flightRetractTime = 0.24;
cp.flightExtendEndTime = 0.38;
cp.flightFootForwardRear = 0.26;
cp.flightFrontSwingOmegaK = 10.0;
cp.flightRearSwingOmegaK = 10.0;
cp.vLand = 1.0;
cp.flightSpeedTarget = 1.0;
cp.vLandFinal = 0.0;
cp.landSpeedHoldTime = 0.60;
cp.landFootBlendTime = 0.33;
cp.landFootHoldFrontMix = 0.0;
cp.landFootHoldRearMix = 1.0;
cp.landLenRecoverStart = 0.245;
cp.landLenRecoverFootGain = 8.0;
cp.landLenRecoverFootMax = 0.18;
cp.landAirExtendLen = 0.34;    % m, direct non-contact pair target during LAND
cp.massScaleCompensationGainHeavy = 0.5; % force compensation beyond the mass-estimate deadband
cp.massScalePitchCompensationGain = 0.5; % light-mass pitch-moment compensation beyond the deadband
cp.massScalePitchCompensationGainHeavy = 0.0;
cp.rollKp = 70.0;
cp.rollKd = 16.0;
cp.rollMomentMax = 15.0;
cp.rollForceBiasMaxFrac = 0.70;
cp.rollLateralKp = 20.0;
cp.rollLateralKd = 24.0;
cp.rollLateralForceMax = 30.0;
cp.lateralVelocityDamping = 40.0; % N per (m/s), dissipative lateral foot-force feedback

% Hip-roll joints keep the neutral lateral stance width when not otherwise
% loaded. This is a direct joint-level torque overlay on the force Jacobian.
cp.hipRollKp = 6.0;           % N m/rad
cp.hipRollKd = 0.35;          % N m s/rad
cp.hipRollTorqueMax = 5.0;    % N m
cp.hipRollLateralVelocityGain = 2.0; % rad per (m/s), boost/flight/landing capture placement

% Yaw retention is generated as a left/right difference in wheel traction.
cp.yawKp = 2.0;               % N m/rad desired yaw moment
cp.yawKd = 0.6;               % N m s/rad
cp.yawMomentMax = 3.0;        % N m
cp.yawForceBiasMax = 8.0;     % N per-pair right-minus-left traction bias

% Re-apply experiment-only overrides so 4-leg-specific fields added above
% can be swept by the same bench mechanism as the planar base parameters.
overrides = tachikomaControllerParamOverrides();
names = fieldnames(overrides);
for k = 1:numel(names)
    if isfield(cp, names{k})
        cp.(names{k}) = overrides.(names{k});
    end
end
end
