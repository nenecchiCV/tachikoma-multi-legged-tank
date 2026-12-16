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
wheelAct = qddActuatorParams('GIM6010-8');
wheelRadius = skeleton.geometry.wheelRadius;
cp.wheelCoulombForceTotal = 4 * wheelAct.coulombFriction / wheelRadius;
cp.wheelViscousForceTotal = 4 * wheelAct.viscousFriction / wheelRadius^2;
cp.wheelFrictionFFGain = 0.70;
cp.wheelKi = 90.0;
cp.wheelIntMax = 0.60;
cp.vDesAccelMax = 1.0;
cp.vDesDecelMax = 4.0;
cp.useWorldAlignedStanceFeet = true;
cp.useRealArmPitchDistribution = true;

% Stage-5 3-D jump tuning. These values are intentionally applied only to
% the independent-four-leg controller; the planar Stage-3 regression keeps
% its validated parameter set in tachikomaControllerParams.
cp.zCrouch = 0.26;
cp.crouchPitchTarget = 0.30;
cp.jumpFootBackFront = -0.03;
cp.jumpFootBackRear = -0.04;
cp.boostRearSwingFF = -400.0;
cp.pitchKd = 8.0;
cp.boostLenSyncKp = 8000.0;
cp.boostLenSyncKd = 1600.0;
cp.flightRetractLen = 0.20;
cp.flightLandLen = 0.34;
cp.useFlightProfileRate = true;
cp.flightRetractTime = 0.24;
cp.flightExtendEndTime = 0.38;
cp.flightFootForwardRear = 0.26;
cp.flightFrontSwingOmegaK = 5.0;
cp.flightRearSwingOmegaK = 5.0;
cp.vLand = 1.0;
cp.flightSpeedTarget = 1.0;
cp.vLandFinal = 0.0;
cp.landSpeedHoldTime = 0.60;
cp.landFootBlendTime = 0.55;
cp.landAirExtendLen = 0.34;    % m, direct non-contact pair target during LAND
cp.rollKp = 35.0;
cp.rollKd = 8.0;
cp.rollMomentMax = 15.0;
cp.rollForceBiasMaxFrac = 0.70;
cp.rollLateralKp = 20.0;
cp.rollLateralKd = 24.0;
cp.rollLateralForceMax = 30.0;

% Hip-roll joints keep the neutral lateral stance width when not otherwise
% loaded. This is a direct joint-level torque overlay on the force Jacobian.
cp.hipRollKp = 6.0;           % N m/rad
cp.hipRollKd = 0.35;          % N m s/rad
cp.hipRollTorqueMax = 5.0;    % N m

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
