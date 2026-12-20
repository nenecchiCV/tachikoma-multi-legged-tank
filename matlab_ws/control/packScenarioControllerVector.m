function v = packScenarioControllerVector(cp, scenario)
%PACKSCENARIOCONTROLLERVECTOR Pack controller scenario values for Simulink.
%   CP is the production parameter struct. SCENARIO may contain controller
%   fields directly or a nested controllerOverride struct; finite fields in
%   the packed layout override the CP values. The result follows the layout
%   documented in applyScenarioControllerVector.

if nargin < 2 || isempty(scenario)
    scenario = struct();
end
if ~isstruct(scenario)
    error('packScenarioControllerVector:invalidScenario', 'scenario must be a struct.');
end
overrides = struct();
cpNames = fieldnames(cp);
scenarioNames = fieldnames(scenario);
for k = 1:numel(scenarioNames)
    name = scenarioNames{k};
    if any(strcmp(name, cpNames))
        overrides.(name) = scenario.(name);
    end
end
if isfield(scenario, 'controllerOverride') && isstruct(scenario.controllerOverride)
    nestedNames = fieldnames(scenario.controllerOverride);
    for k = 1:numel(nestedNames)
        overrides.(nestedNames{k}) = scenario.controllerOverride.(nestedNames{k});
    end
end

merged = cp;
names = fieldnames(overrides);
for k = 1:numel(names)
    merged.(names{k}) = overrides.(names{k});
end

v = zeros(117, 1);
v(1) = 1.0;
v(2) = merged.vDrive;
v(3) = merged.vJump;
v(4) = merged.triggerDist;
v(5) = merged.vDesAccelMax;
v(6) = merged.vDesDecelMax;
v(7) = merged.wheelKp;
v(8) = merged.wheelKi;
v(9) = merged.wheelFrictionFFGain;
v(10) = merged.wheelForceTotalMax;
v(11) = merged.wheelCoulombForceTotal;
v(12) = merged.wheelViscousForceTotal;

profileEnable = false;
profileTime = [0.0, 1.0, 2.0, 3.0];
profileSpeed = [0.0, merged.vDrive, merged.vDrive, 0.0];
if isfield(merged, 'driveProfileEnable')
    profileEnable = logical(merged.driveProfileEnable);
end
if isfield(merged, 'driveProfileTime') && numel(merged.driveProfileTime) == 4
    profileTime = merged.driveProfileTime(:).';
end
if isfield(merged, 'driveProfileSpeed') && numel(merged.driveProfileSpeed) == 4
    profileSpeed = merged.driveProfileSpeed(:).';
end
v(13) = double(profileEnable);
v(14:17) = profileTime(:);
v(18:21) = profileSpeed(:);

wheelDriveMode = 1.0;
if isfield(merged, 'wheelDrivenMask') && numel(merged.wheelDrivenMask) == 4 && ...
        ~all(merged.wheelDrivenMask(:))
    wheelDriveMode = 2.0;
end
v(22) = wheelDriveMode;
v(23) = merged.pitchKd;
v(24) = merged.wheelPitchMomentFF;
v(25) = merged.driveHeight;
v(26) = merged.driveFootOffsetFront;
v(27) = merged.driveFootOffsetRear;
v(28) = double(merged.useWorldAlignedStanceFeet);
v(29) = merged.pitchKp;
v(30) = merged.yawKp;
v(31) = merged.yawKd;
v(32) = merged.swingKpStance;
v(33) = merged.driveHeightRampTime;
v(34) = merged.swingKdStance;
v(35) = merged.heightKp;
v(36) = merged.heightKd;
v(37) = merged.wheelIntMax;
v(38) = merged.wheelPitchFFMax;
v(39) = merged.rollKp;
v(40) = merged.rollKd;
v(41) = merged.landAbsorbLen;
v(42) = merged.landLenRecoverStart;
v(43) = merged.landLenRecoverFootGain;
v(44) = merged.landLenRecoverFootMax;
v(45) = merged.flightLandLen;
v(46) = merged.landPitchKp;
v(47) = merged.landPitchKd;
v(48) = merged.vLand;
v(49) = merged.flightRetractLen;
v(50) = merged.flightRetractTime;
v(51) = merged.flightExtendEndTime;
v(52) = merged.lenKpFlight;
v(53) = merged.flightFootForward;
v(54) = merged.flightFootForwardRear;
v(55) = merged.flightFootHoldTime;
v(56) = merged.flightFootForwardEndTime;
v(57) = merged.flightFrontSwingOmegaK;
v(58) = merged.flightRearSwingOmegaK;
v(59) = merged.rollMomentMax;
v(60) = merged.rollForceBiasMaxFrac;
v(61) = merged.rollLateralKp;
v(62) = merged.rollLateralKd;
v(63) = merged.rollLateralForceMax;
v(64) = merged.hipRollKp;
v(65) = merged.hipRollKd;
v(66) = merged.hipRollTorqueMax;
v(67) = merged.lateralVelocityDamping;
v(68) = merged.hipRollLateralVelocityGain;
v(69) = merged.hipRollAngleRefMax;
v(70) = double(merged.useEdgeTimeTrigger);
v(71) = merged.triggerEdgeTime;
v(72) = merged.triggerPitchRateTimeGain;
v(73) = double(merged.useMassScaleCompensation);
v(74) = double(merged.useLandRearEdgeHold);
v(75) = merged.landRearEdgeClearance;
v(76) = merged.landRearEdgeBlendDistance;
v(77) = merged.landFootHoldFrontMix;
v(78) = merged.landFootHoldRearMix;
v(79) = merged.massScaleCompensationGain;
v(80) = merged.massScalePitchCompensationGain;
v(81) = merged.massScaleCompensationGainHeavy;
v(82) = merged.massScalePitchCompensationGainHeavy;
v(83) = merged.massScaleCompensationDeadband;
v(84) = merged.vLiftTarget;
v(85) = merged.boostAzMax;
v(86) = merged.boostPitchKp;
v(87) = merged.boostPitchKd;
v(88) = merged.boostRearSwingFF;
v(89) = merged.boostFrontSwingFF;
v(90) = merged.boostRearSwingOmegaK;
v(91) = merged.boostFrontSwingOmegaK;
v(92) = merged.boostSwingOmegaForceMax;
v(93) = merged.crouchPitchTarget;
v(94) = merged.crouchTime;
v(95) = merged.jumpWheelForceMax;
v(96) = merged.landFootBlendTime;
v(97) = merged.landSpeedHoldTime;
v(98) = merged.flightSwingOmegaHoldTime;
v(99) = merged.flightSwingOmegaFadeTime;
v(100) = merged.wheelLossScaleDeadband;
v(101) = merged.wheelLossEstimateMinTime;
v(102) = double(merged.useJumpRobustnessAdaptation);
v(103) = merged.frictionAdaptLowScale;
v(104) = merged.frictionAdaptHighScale;
v(105) = merged.boostRearSwingFFLowFriction;
v(106) = merged.yawKdLowFriction;
v(107) = merged.jumpWheelForceMaxHighFriction;
v(108) = merged.boostFrontSwingFFHighFriction;
v(109) = merged.vJumpHighFriction;
v(110) = merged.landAbsorbLenLowFriction;
v(111) = merged.landAbsorbLenHeavyMass;
v(112) = merged.heavyMassAdaptFullScale;
v(113) = merged.rollKdLowFriction;
v(114) = merged.rollLateralKpLowFriction;
v(115) = merged.vJumpLowFriction;
v(116) = merged.vJumpHeavyMass;
v(117) = merged.lateralVelocityDampingLowFriction;
end
