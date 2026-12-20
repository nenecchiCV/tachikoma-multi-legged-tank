function cp = applyScenarioControllerVector(cp, v)
%APPLYSCENARIOCONTROLLERVECTOR Apply packed scenario values to controller parameters.
%   Vector layout (1-based):
%    1 enable, 2 vDrive, 3 vJump, 4 triggerDist, 5 vDesAccelMax,
%    6 vDesDecelMax, 7 wheelKp, 8 wheelKi, 9 wheelFrictionFFGain,
%   10 wheelForceTotalMax, 11 wheelCoulombForceTotal,
%   12 wheelViscousForceTotal, 13 driveProfileEnable,
%   14:17 driveProfileTime, 18:21 driveProfileSpeed,
%   22 wheelDriveMode (1=all, 2=rear), 23 pitchKd,
%   24 wheelPitchMomentFF, 25 driveHeight, 26:27 drive foot offsets,
%   28 useWorldAlignedStanceFeet, 29 pitchKp, 30 yawKp, 31 yawKd,
%   32 swingKpStance, 33 driveHeightRampTime, 34 swingKdStance,
%   35 heightKp, 36 heightKd, 37 wheelIntMax, 38 wheelPitchFFMax,
%   39 rollKp, 40 rollKd, 41 landAbsorbLen, 42:44 landing leg-length
%   recovery, 45 flightLandLen, 46 landPitchKp, 47 landPitchKd, 48 vLand,
%   49:52 flight retraction/extension profile and gain, 53:56 flight
%   foot-forward profile, 57:58 flight swing angular-rate feedback,
%   59:66 roll/lateral authority and hip-roll joint stiffness,
%   67 lateral velocity damping, 68:69 hip-roll lateral foot placement,
%   70:72 edge-time launch trigger, 73 mass-scale compensation enable,
%   74:78 rear-edge landing hold and individual foot-hold mixes,
%   79:80 light-mass force/pitch compensation gains,
%   81:82 heavy-mass force/pitch compensation gains, 83 nominal deadband,
%   84:92 boost vertical/pitch/swing control, 93:95 crouch and traction,
%   96:99 landing blend and flight swing-feedback fade, 100 friction deadband, 101 estimation start time,
%   102:112 mass/friction jump-robustness adaptation enable, reference scales,
%   and adaptive parameter targets, 113:116 additional low-friction/heavy-mass
%   jump-speed and lateral targets, 117 low-friction lateral velocity damping.
%   The zero vector is the production default and leaves CP unchanged.

if numel(v) < 1 || v(1) == 0
    return;
end
v = v(:);
if numel(v) < 117
    defaults = packScenarioControllerVector(cp, struct());
    firstMissing = numel(v) + 1;
    v(end+1:117) = defaults(firstMissing:117);
end

cp.vDrive = v(2);
cp.vJump = v(3);
cp.triggerDist = v(4);
cp.vDesAccelMax = v(5);
cp.vDesDecelMax = v(6);
cp.wheelKp = v(7);
cp.wheelKi = v(8);
cp.wheelFrictionFFGain = v(9);
cp.wheelForceTotalMax = v(10);
cp.wheelCoulombForceTotal = v(11);
cp.wheelViscousForceTotal = v(12);
cp.driveProfileEnable = logical(v(13));
cp.driveProfileTime = v(14:17).';
cp.driveProfileSpeed = v(18:21).';
if v(22) == 2
    cp.wheelDrivenMask = [false; false; true; true];
else
    cp.wheelDrivenMask = true(4, 1);
end
cp.pitchKd = v(23);
cp.wheelPitchMomentFF = v(24);
cp.driveHeight = v(25);
cp.driveFootOffsetFront = v(26);
cp.driveFootOffsetRear = v(27);
cp.useWorldAlignedStanceFeet = logical(v(28));
cp.pitchKp = v(29);
cp.yawKp = v(30);
cp.yawKd = v(31);
cp.swingKpStance = v(32);
cp.driveHeightRampTime = v(33);
cp.swingKdStance = v(34);
cp.heightKp = v(35);
cp.heightKd = v(36);
cp.wheelIntMax = v(37);
cp.wheelPitchFFMax = v(38);
cp.rollKp = v(39);
cp.rollKd = v(40);
cp.landAbsorbLen = v(41);
cp.landLenRecoverStart = v(42);
cp.landLenRecoverFootGain = v(43);
cp.landLenRecoverFootMax = v(44);
cp.flightLandLen = v(45);
cp.landPitchKp = v(46);
cp.landPitchKd = v(47);
cp.vLand = v(48);
cp.flightRetractLen = v(49);
cp.flightRetractTime = v(50);
cp.flightExtendEndTime = v(51);
cp.lenKpFlight = v(52);
cp.flightFootForward = v(53);
cp.flightFootForwardRear = v(54);
cp.flightFootHoldTime = v(55);
cp.flightFootForwardEndTime = v(56);
cp.flightFrontSwingOmegaK = v(57);
cp.flightRearSwingOmegaK = v(58);
cp.rollMomentMax = v(59);
cp.rollForceBiasMaxFrac = v(60);
cp.rollLateralKp = v(61);
cp.rollLateralKd = v(62);
cp.rollLateralForceMax = v(63);
cp.hipRollKp = v(64);
cp.hipRollKd = v(65);
cp.hipRollTorqueMax = v(66);
cp.lateralVelocityDamping = v(67);
cp.hipRollLateralVelocityGain = v(68);
cp.hipRollAngleRefMax = v(69);
cp.useEdgeTimeTrigger = logical(v(70));
cp.triggerEdgeTime = v(71);
cp.triggerPitchRateTimeGain = v(72);
cp.useMassScaleCompensation = logical(v(73));
cp.useLandRearEdgeHold = logical(v(74));
cp.landRearEdgeClearance = v(75);
cp.landRearEdgeBlendDistance = v(76);
cp.landFootHoldFrontMix = v(77);
cp.landFootHoldRearMix = v(78);
cp.massScaleCompensationGain = v(79);
cp.massScalePitchCompensationGain = v(80);
cp.massScaleCompensationGainHeavy = v(81);
cp.massScalePitchCompensationGainHeavy = v(82);
cp.massScaleCompensationDeadband = v(83);
cp.vLiftTarget = v(84);
cp.boostAzMax = v(85);
cp.boostPitchKp = v(86);
cp.boostPitchKd = v(87);
cp.boostRearSwingFF = v(88);
cp.boostFrontSwingFF = v(89);
cp.boostRearSwingOmegaK = v(90);
cp.boostFrontSwingOmegaK = v(91);
cp.boostSwingOmegaForceMax = v(92);
cp.crouchPitchTarget = v(93);
cp.crouchTime = v(94);
cp.jumpWheelForceMax = v(95);
cp.landFootBlendTime = v(96);
cp.landSpeedHoldTime = v(97);
cp.flightSwingOmegaHoldTime = v(98);
cp.flightSwingOmegaFadeTime = v(99);
cp.wheelLossScaleDeadband = v(100);
cp.wheelLossEstimateMinTime = v(101);
cp.useJumpRobustnessAdaptation = logical(v(102));
cp.frictionAdaptLowScale = v(103);
cp.frictionAdaptHighScale = v(104);
cp.boostRearSwingFFLowFriction = v(105);
cp.yawKdLowFriction = v(106);
cp.jumpWheelForceMaxHighFriction = v(107);
cp.boostFrontSwingFFHighFriction = v(108);
cp.vJumpHighFriction = v(109);
cp.landAbsorbLenLowFriction = v(110);
cp.landAbsorbLenHeavyMass = v(111);
cp.heavyMassAdaptFullScale = v(112);
cp.rollKdLowFriction = v(113);
cp.rollLateralKpLowFriction = v(114);
cp.vJumpLowFriction = v(115);
cp.vJumpHeavyMass = v(116);
cp.lateralVelocityDampingLowFriction = v(117);
end
