function target = tachikomaDrivingShapeSchedule(speed, yawRate, options)
%TACHIKOMADRIVINGSHAPESCHEDULE Speed/yaw-dependent driving shape target.
%   This is the Stage-1 design input for the Stage-4 driving controller
%   (#57). SPEED is the absolute planar speed command in m/s and YAWRATE is
%   the signed yaw-rate command in rad/s. Longitudinal shape parameters are
%   interpolated over speed: low speed is compact for turning, high speed is
%   long and low for stability. Hip-roll width has a speed-dependent base
%   value and a maneuver boost up to 24 deg, preserving at least 21 deg of
%   the +/-45 deg hip-roll travel for suspension and attitude correction.

arguments
    speed (1, 1) double = 0.0
    yawRate (1, 1) double = 0.0
    options.maxSpeedForSchedule (1, 1) double = 2.0
    options.yawRateForFullBoost (1, 1) double = 1.5
    options.maxOutwardRollDeg (1, 1) double = 24.0
end

speedUse = min(max(abs(speed), 0.0), options.maxSpeedForSchedule);
speedGrid = [0.0, 0.8, 1.5, 2.0];
verticalGrid = [0.31, 0.30, 0.29, 0.28];
frontGrid = [-0.06, -0.05, -0.05, -0.06];
rearGrid = [-0.02, 0.03, 0.08, 0.12];
baseRollGrid = [18.0, 17.0, 16.0, 16.0];

verticalLegLength = interp1(speedGrid, verticalGrid, speedUse, 'linear');
frontForwardOffset = interp1(speedGrid, frontGrid, speedUse, 'linear');
rearBackwardOffset = interp1(speedGrid, rearGrid, speedUse, 'linear');
baseRollDeg = interp1(speedGrid, baseRollGrid, speedUse, 'linear');
maneuverSeverity = min(abs(yawRate) / max(options.yawRateForFullBoost, 1e-9), 1.0);
outwardRollDeg = min(baseRollDeg + 6.0 * maneuverSeverity, options.maxOutwardRollDeg);

shape = computeTachikomaVehicleShape(verticalLegLength, frontForwardOffset, ...
    rearBackwardOffset, outwardRollDeg);
if ~shape.kinematicallyFeasible
    error('tachikomaDrivingShapeSchedule:infeasibleShape', ...
        'scheduled shape violates a joint or radial limit');
end
metrics = evaluateTachikomaSkidSteerShape(shape);
rollRad = deg2rad(outwardRollDeg);

target = struct();
target.verticalLegLength = verticalLegLength;
target.frontForwardOffset = frontForwardOffset;
target.rearBackwardOffset = rearBackwardOffset;
target.outwardRollDeg = outwardRollDeg;
target.maneuverSeverity = maneuverSeverity;
target.driveHeight = shape.bodyHeight;
target.driveFootOffsetFront = frontForwardOffset;
target.driveFootOffsetRear = -rearBackwardOffset;
target.hipRollAngleRef = [rollRad; -rollRad; rollRad; -rollRad];
target.wheelbase = shape.wheelbase;
target.track = shape.track;
target.bodyHeight = shape.bodyHeight;
target.comHeight = shape.comHeight;
target.steerabilityRatio = metrics.steerabilityRatio;
target.conservativeSpotTurnFeasible = metrics.conservativeSpotTurnFeasible;
target.lateralAccelerationLimit = metrics.lateralAccelerationLimit;
target.shape = shape;
target.characteristics = metrics;
end
