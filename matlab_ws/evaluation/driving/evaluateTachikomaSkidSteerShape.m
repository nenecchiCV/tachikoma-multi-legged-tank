function metrics = evaluateTachikomaSkidSteerShape(shape, speeds, options)
%EVALUATETACHIKOMASKIDSTEERSHAPE Quasi-static skid-steer characteristics.
%   The turning-resistance bound treats each wheel as a point contact whose
%   lateral friction is fully saturated while scrubbing. This is a conservative
%   low-speed bound, not a calibrated tire model. Longitudinal steering
%   authority is limited by static friction at the normally loaded wheels;
%   the Repeat Max continuous output force is higher than that friction limit
%   for the mass range considered here. Kinematic turning-radius columns are
%   dynamic stability lower bounds and must be read together with the
%   conservative steerability margin.

arguments
    shape struct
    speeds (1, :) double = [0.5, 1.0, 1.5, 2.0]
    options.muStatic (1, 1) double = 0.84
    options.muDynamic (1, 1) double = 0.80
    options.gravity (1, 1) double = 9.81
    options.wheelRadius (1, 1) double = 0.03
    options.wheelNoLoadSpeedRpm (1, 1) double = 1151.0
end

weight = shape.totalMass * options.gravity;
relX = shape.contactXY(:, 1) - shape.comXY(1);
relY = shape.contactXY(:, 2) - shape.comXY(2);
normal = shape.normalPerWheel(:);
if abs(sum(normal) - weight) > 1e-9
    error('evaluateTachikomaSkidSteerShape:normalSum', 'normal-force allocation is inconsistent');
end
turnResistanceMoment = options.muDynamic * sum(normal .* abs(relX));
availableYawMoment = options.muStatic * sum(normal .* abs(relY));
steerabilityRatio = availableYawMoment / max(turnResistanceMoment, 1e-12);
steerabilityMargin = steerabilityRatio - 1.0;
yawAccelerationAuthority = availableYawMoment / max(shape.yawInertia, 1e-12);
lateralAccelerationLimit = options.gravity * (0.5 * shape.track) / max(shape.comHeight, 1e-9);
wheelSpeedLimit = options.wheelNoLoadSpeedRpm * 2.0 * pi / 60.0 * options.wheelRadius;

speedMetrics = struct('speed', {}, 'rolloverRadius', {}, 'wheelSpeedRadius', {}, ...
    'minimumTurnRadius', {}, 'outerWheelSpeedAtMinRadius', {}, ...
    'lateralAccelerationAtMinRadius', {});
for k = 1:numel(speeds)
    v = speeds(k);
    rolloverRadius = v^2 / max(lateralAccelerationLimit, 1e-9);
    if v >= wheelSpeedLimit
        wheelSpeedRadius = Inf;
    elseif v <= 0.0
        wheelSpeedRadius = 0.0;
    else
        wheelSpeedRadius = 0.5 * shape.track / (wheelSpeedLimit / v - 1.0);
    end
    minimumTurnRadius = max(rolloverRadius, wheelSpeedRadius);
    if isfinite(minimumTurnRadius) && minimumTurnRadius > 0.0
        outerWheelSpeed = v * (1.0 + 0.5 * shape.track / minimumTurnRadius);
        lateralAcc = v^2 / minimumTurnRadius;
    elseif minimumTurnRadius == 0.0
        outerWheelSpeed = v;
        lateralAcc = 0.0;
    else
        outerWheelSpeed = Inf;
        lateralAcc = Inf;
    end
    speedMetrics(k).speed = v;
    speedMetrics(k).rolloverRadius = rolloverRadius;
    speedMetrics(k).wheelSpeedRadius = wheelSpeedRadius;
    speedMetrics(k).minimumTurnRadius = minimumTurnRadius;
    speedMetrics(k).outerWheelSpeedAtMinRadius = outerWheelSpeed;
    speedMetrics(k).lateralAccelerationAtMinRadius = lateralAcc;
end

metrics = shape;
metrics.assumptions = struct('muStatic', options.muStatic, ...
    'muDynamic', options.muDynamic, ...
    'gravity', options.gravity, ...
    'wheelSpeedLimit', wheelSpeedLimit, ...
    'model', "point-contact saturated lateral-friction upper bound");
metrics.turnResistanceMoment = turnResistanceMoment;
metrics.availableYawMoment = availableYawMoment;
metrics.steerabilityRatio = steerabilityRatio;
metrics.steerabilityMargin = steerabilityMargin;
metrics.conservativeSpotTurnFeasible = steerabilityRatio >= 1.0;
metrics.yawAccelerationAuthority = yawAccelerationAuthority;
metrics.lateralAccelerationLimit = lateralAccelerationLimit;
metrics.speedMetrics = speedMetrics;
end
