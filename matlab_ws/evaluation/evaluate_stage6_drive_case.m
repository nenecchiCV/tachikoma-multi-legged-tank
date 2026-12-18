function extra = evaluate_stage6_drive_case(result, commonMetrics, caseSpec)
%EVALUATE_STAGE6_DRIVE_CASE Evaluate acceleration/cruise/deceleration evidence.
%   The profile convention used by the Stage-6 drive matrix is
%   tau=[0,2,5,7] s, speed=[0,2,2,0] m/s, measured after the fixed 0.25 s
%   estimator-calibration interval. Wheel-torque statistics are evaluated
%   during the latter half of the cruise/climb interval so acceleration
%   transients do not dominate the comparison with continuous torque targets.

arguments
    result (1, 1) struct
    commonMetrics (1, 1) struct
    caseSpec (1, 1) struct
end

extra = struct();
pm = result.phaseMetrics;
t = pm.channels.time(:).';
vx = reshape(pm.channels.velocity(1, :), 1, []);
vz = reshape(pm.channels.velocity(3, :), 1, []);
x = reshape(pm.channels.position(1, :), 1, []);
y = reshape(pm.channels.position(3, :), 1, []);
rollDeg = rad2deg(reshape(pm.rollTrace, 1, []));
pitchDeg = rad2deg(reshape(pm.pitchTrace, 1, []));
yawDeg = rad2deg(reshape(pm.yawTrace, 1, []));

scenario = result.scenario;
if isfield(scenario, 'driveProfileTime') && numel(scenario.driveProfileTime) == 4
    profileTime = scenario.driveProfileTime(:).';
else
    profileTime = [0, 2, 5, 7];
end
if isfield(scenario, 'driveProfileSpeed') && numel(scenario.driveProfileSpeed) == 4
    profileSpeed = scenario.driveProfileSpeed(:).';
else
    profileSpeed = [0, 2, 2, 0];
end
if isfield(scenario, 'slopeAngleDeg')
    slopeDeg = scenario.slopeAngleDeg;
else
    slopeDeg = 0;
end

controllerVector = result.scenarioVariables.tachikomaScenarioControllerVector;
rear2wd = numel(controllerVector) >= 22 && controllerVector(22) == 2;
if rear2wd
    drivenMask = [false; false; true; true];
    torqueTarget = 0.44;
    driveMode = "rear2WD";
else
    drivenMask = true(4, 1);
    torqueTarget = 0.22;
    driveMode = "4WD";
end

calibrationTime = 0.25;
cruiseWindow = calibrationTime + [profileTime(2) + 0.5, profileTime(3)];
accelWindow = calibrationTime + [profileTime(1), profileTime(2)];
if commonMetrics.faultOccurred && isfinite(commonMetrics.faultTime)
    % Once a wheelie/FAULT starts, actuator commands are recovery transients
    % rather than evidence for the acceleration torque budget. Cap the
    % acceleration evaluation just before the transition.
    accelWindow(2) = min(accelWindow(2), commonMetrics.faultTime - 0.02);
end
holdStart = calibrationTime + profileTime(4) + 0.25;
cruiseMask = t >= cruiseWindow(1) & t <= cruiseWindow(2);
accelMask = t >= accelWindow(1) & t <= accelWindow(2);
holdMask = t >= holdStart;

surfaceSpeedTarget = profileSpeed(2);
targetCruiseVx = surfaceSpeedTarget * cosd(slopeDeg);
if any(cruiseMask)
    extra.cruiseVxMean = mean(vx(cruiseMask), 'omitnan');
    extra.cruiseVxMax = max(vx(cruiseMask));
    extra.cruiseVxMin = min(vx(cruiseMask));
    extra.cruiseVxMeanAbsError = mean(abs(vx(cruiseMask) - targetCruiseVx), 'omitnan');
    extra.cruisePitchAbsMaxDeg = max(abs(pitchDeg(cruiseMask)));
    extra.cruiseRollAbsMaxDeg = max(abs(rollDeg(cruiseMask)));
    extra.cruiseYawAbsMaxDeg = max(abs(yawDeg(cruiseMask)));
else
    extra.cruiseVxMean = NaN;
    extra.cruiseVxMax = NaN;
    extra.cruiseVxMin = NaN;
    extra.cruiseVxMeanAbsError = NaN;
    extra.cruisePitchAbsMaxDeg = NaN;
    extra.cruiseRollAbsMaxDeg = NaN;
    extra.cruiseYawAbsMaxDeg = NaN;
end
extra.accelEvalEndTime = accelWindow(2);
extra.accelEvalDuration = max(0, accelWindow(2) - accelWindow(1));
if any(accelMask)
    extra.accelVxMax = max(vx(accelMask));
else
    extra.accelVxMax = NaN;
end

[~, endIndex] = max(t);
extra.stopVxEnd = vx(endIndex);
extra.stopVzEnd = vz(endIndex);
extra.bodyXEnd = x(endIndex);
extra.bodyYEnd = y(endIndex);
if any(holdMask)
    holdIndex = find(holdMask, 1, 'first');
    extra.stopHoldDriftX = max(abs(x(holdMask) - x(holdIndex)));
    extra.stopHoldMaxAbsVx = max(abs(vx(holdMask)));
else
    extra.stopHoldDriftX = NaN;
    extra.stopHoldMaxAbsVx = NaN;
end

wheelOut = squeeze(pm.actuatorTorque(:, 4, :));
wheelMotor = squeeze(pm.actuatorMotorTorque(:, 4, :));
if any(cruiseMask)
    outDriven = abs(wheelOut(drivenMask, cruiseMask));
    motorDriven = abs(wheelMotor(drivenMask, cruiseMask));
    extra.cruiseMeanAbsWheelTorqueDriven = mean(outDriven(:), 'omitnan');
    extra.cruisePeakAbsWheelTorqueDriven = max(outDriven(:));
    extra.cruiseMeanAbsMotorTorqueDriven = mean(motorDriven(:), 'omitnan');
    extra.cruisePeakAbsMotorTorqueDriven = max(motorDriven(:));
else
    extra.cruiseMeanAbsWheelTorqueDriven = NaN;
    extra.cruisePeakAbsWheelTorqueDriven = NaN;
    extra.cruiseMeanAbsMotorTorqueDriven = NaN;
    extra.cruisePeakAbsMotorTorqueDriven = NaN;
end
if any(accelMask)
    outAccel = abs(wheelOut(drivenMask, accelMask));
    motorAccel = abs(wheelMotor(drivenMask, accelMask));
    extra.accelMeanAbsWheelTorqueDriven = mean(outAccel(:), 'omitnan');
    extra.accelPeakAbsWheelTorqueDriven = max(outAccel(:));
    extra.accelMeanAbsMotorTorqueDriven = mean(motorAccel(:), 'omitnan');
    extra.accelPeakAbsMotorTorqueDriven = max(motorAccel(:));
else
    extra.accelMeanAbsWheelTorqueDriven = NaN;
    extra.accelPeakAbsWheelTorqueDriven = NaN;
    extra.accelMeanAbsMotorTorqueDriven = NaN;
    extra.accelPeakAbsMotorTorqueDriven = NaN;
end
% The 0.22/0.44 N m budget in docs/plan/03 is output-side traction torque
% for acceleration plus grade. Internal motor/gear friction is reported
% separately and is not charged against that traction budget. Flat cases use
% the acceleration phase; slope cases use the climb phase as their steady
% high-load phase.
if slopeDeg == 0
    extra.torqueComparisonPhase = "acceleration";
    extra.torqueComparisonMean = extra.accelMeanAbsWheelTorqueDriven;
    extra.torqueComparisonPeak = extra.accelPeakAbsWheelTorqueDriven;
else
    extra.torqueComparisonPhase = "slope climb";
    extra.torqueComparisonMean = extra.cruiseMeanAbsWheelTorqueDriven;
    extra.torqueComparisonPeak = extra.cruisePeakAbsWheelTorqueDriven;
end

extra.driveMode = driveMode;
extra.rear2wd = rear2wd;
extra.slopeDeg = slopeDeg;
extra.surfaceSpeedTarget = surfaceSpeedTarget;
extra.targetCruiseVx = targetCruiseVx;
extra.torqueTargetPerDrivenWheel = torqueTarget;
extra.outputTorqueTargetMargin = torqueTarget - extra.torqueComparisonMean;
extra.outputTorqueTargetMet = extra.torqueComparisonMean <= torqueTarget;
extra.outputTorqueTargetPeakMargin = torqueTarget - extra.torqueComparisonPeak;
extra.outputTorqueTargetPeakMet = extra.torqueComparisonPeak <= torqueTarget;
extra.motorTorqueTargetMargin = torqueTarget - extra.cruiseMeanAbsMotorTorqueDriven;
extra.motorTorqueTargetMet = extra.cruiseMeanAbsMotorTorqueDriven <= torqueTarget;
extra.reachedCruise = extra.cruiseVxMax >= 0.90 * targetCruiseVx;
extra.stopHeld = abs(extra.stopVxEnd) <= 0.10 && extra.stopHoldMaxAbsVx <= 0.15 && extra.stopHoldDriftX <= 0.05;
pitchLimitDeg = max(5.0, abs(slopeDeg) + 2.0);
extra.attitudeAcceptable = extra.cruisePitchAbsMaxDeg <= pitchLimitDeg && extra.cruiseRollAbsMaxDeg <= 5.0;
extra.drivePass = commonMetrics.modeEnd == 1 && ~commonMetrics.faultOccurred && ...
    extra.reachedCruise && extra.stopHeld && extra.attitudeAcceptable;
if isfield(caseSpec, 'label')
    extra.label = string(caseSpec.label);
else
    extra.label = "drive case";
end
end
