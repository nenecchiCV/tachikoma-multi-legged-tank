function cpEff = applyJumpRobustnessAdaptation4Leg(cp, est, wheelLossScale)
%APPLYJUMPROBUSTNESSADAPTATION4LEG Schedule jump gains from online mass/friction estimates.
%   The schedule is inactive around the nominal friction scale through the
%   same deadband as the wheel-loss feedforward. Low-friction adaptation
%   preserves takeoff rotational balance and landing absorption; high-friction
%   adaptation removes the boost traction disturbance and restores forward
%   speed. Heavy-mass adaptation deepens landing absorption only after the
%   mass estimate leaves the compensation deadband.

cpEff = cp;
if ~isfield(cp, 'useJumpRobustnessAdaptation') || ~cp.useJumpRobustnessAdaptation
    return;
end

scaleUse = deadbandedWheelLossScale(wheelLossScale, cp);
lowScale = max(cp.frictionAdaptLowScale, 0.05);
highScale = max(cp.frictionAdaptHighScale, 1.01);
lowBlend = smooth01((1.0 - scaleUse) / max(1.0 - lowScale, 1e-9));
highBlend = smooth01((scaleUse - 1.0) / max(highScale - 1.0, 1e-9));

cpEff.boostRearSwingFF = cp.boostRearSwingFF + ...
    lowBlend * (cp.boostRearSwingFFLowFriction - cp.boostRearSwingFF);
cpEff.yawKd = cp.yawKd + ...
    lowBlend * (cp.yawKdLowFriction - cp.yawKd);
cpEff.rollKd = cp.rollKd + ...
    lowBlend * (cp.rollKdLowFriction - cp.rollKd);
cpEff.rollLateralKp = cp.rollLateralKp + ...
    lowBlend * (cp.rollLateralKpLowFriction - cp.rollLateralKp);
cpEff.lateralVelocityDamping = cp.lateralVelocityDamping + ...
    lowBlend * (cp.lateralVelocityDampingLowFriction - cp.lateralVelocityDamping);
cpEff.jumpWheelForceMax = cp.jumpWheelForceMax + ...
    highBlend * (cp.jumpWheelForceMaxHighFriction - cp.jumpWheelForceMax);
cpEff.boostFrontSwingFF = cp.boostFrontSwingFF + ...
    highBlend * (cp.boostFrontSwingFFHighFriction - cp.boostFrontSwingFF);
cpEff.vLand = cp.vLand + ...
    highBlend * (cp.vLandHighFriction - cp.vLand);
cpEff.vJump = cp.vJump + lowBlend * (cp.vJumpLowFriction - cp.vJump) + ...
    highBlend * (cp.vJumpHighFriction - cp.vJump);

massScale = 1.0;
if isfield(est, 'massScaleEstimate') && isfinite(est.massScaleEstimate)
    massScale = est.massScaleEstimate;
elseif isfield(est, 'massScale') && isfinite(est.massScale)
    massScale = est.massScale;
end
massScale = min(max(massScale, 0.80), 1.20);
deadband = max(cp.massScaleCompensationDeadband, 0.0);
fullDelta = max(cp.heavyMassAdaptFullScale - 1.0, deadband + 1e-6);
massBlend = smooth01((massScale - 1.0 - deadband) / max(fullDelta - deadband, 1e-9));
lightScale = min(cp.lightMassAdaptFullScale, 1.0 - deadband - 1e-6);
lightDelta = max(1.0 - deadband - lightScale, 1e-9);
lightBlend = smooth01((1.0 - deadband - massScale) / lightDelta);

timeWeight = max(lowBlend, lightBlend);
if timeWeight > 0.0
    timeSum = lowBlend + lightBlend;
    timeTarget = (lowBlend * cp.landAbsorbTimeLowFriction + ...
        lightBlend * cp.landAbsorbTimeLightMass) / timeSum;
    cpEff.landAbsorbTime = cp.landAbsorbTime + timeWeight * (timeTarget - cp.landAbsorbTime);
end

landWeight = max([lowBlend, highBlend, massBlend]);
if landWeight > 0.0
    weightSum = lowBlend + highBlend + massBlend;
    if weightSum > 0.0
        landTarget = (lowBlend * cp.landAbsorbLenLowFriction + ...
            highBlend * cp.landAbsorbLenHighFriction + ...
            massBlend * cp.landAbsorbLenHeavyMass) / weightSum;
    else
        landTarget = cp.landAbsorbLen;
    end
    cpEff.landAbsorbLen = cp.landAbsorbLen + landWeight * (landTarget - cp.landAbsorbLen);
end
cpEff.vJump = cpEff.vJump + massBlend * (cp.vJumpHeavyMass - cpEff.vJump);
end

function blend = smooth01(x)
x = min(max(x, 0.0), 1.0);
blend = x * x * (3.0 - 2.0 * x);
end
