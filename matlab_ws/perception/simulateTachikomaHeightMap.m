function [heightMap, info] = simulateTachikomaHeightMap(terrain, robotPose, options)
%SIMULATETACHIKOMAHEIGHTMAP Simulate a robot-centric probabilistic height map.
%   The truth terrain remains outside the estimator/controller path. This
%   function creates a measurement product in a yaw-aligned robot-centric
%   grid, with range noise, attitude-drift-induced lateral-height coupling,
%   finite range, update-rate quantization, and latency. HEIGHT, LOWER, and
%   UPPER are measured estimates rather than truth.

arguments
    terrain struct
    robotPose
    options.time (1, 1) double = 0.0
    options.radius (1, 1) double = 1.5
    options.resolution (1, 1) double = 0.02
    options.updateRate (1, 1) double = 30.0
    options.latency (1, 1) double = 0.025
    options.rangeNoiseStd (1, 1) double = 0.004
    options.distanceNoiseStd (1, 1) double = 0.004
    options.attitudeDriftStd (1, 1) double = 0.0025
    options.maxRange (1, 1) double = 1.5
    options.confidenceZ (1, 1) double = 1.96
    options.seed (1, 1) double = 1
end

if options.radius <= 0 || options.resolution <= 0 || options.updateRate <= 0 || ...
        options.maxRange <= 0 || options.latency < 0
    error('simulateTachikomaHeightMap:invalidOption', ...
        'radius, resolution, update rate, max range, and latency are inconsistent.');
end

sampleIndex = floor((options.time - options.latency) * options.updateRate);
measurementTime = sampleIndex / options.updateRate;
pose = resolvePose(robotPose, measurementTime);

localVector = -options.radius:options.resolution:options.radius;
if localVector(end) < options.radius
    localVector(end+1) = options.radius; %#ok<AGROW>
end
[lx, ly] = meshgrid(localVector, localVector);
cy = cos(pose.yaw);
sy = sin(pose.yaw);
xWorld = pose.x + cy * lx - sy * ly;
yWorld = pose.y + sy * lx + cy * ly;
truthHeight = sampleTachikomaTerrainHeight(terrain, xWorld, yWorld);
cellRange = hypot(xWorld - pose.x, yWorld - pose.y);

variance = options.rangeNoiseStd^2 + ...
    (options.distanceNoiseStd * cellRange).^2 + ...
    (options.attitudeDriftStd * cellRange).^2;
sigma = sqrt(variance);
noiseSeed = mod(round(options.seed) + 7919 * max(0, sampleIndex + 100000), 2^32 - 1);
rng(noiseSeed, 'twister');
noise = sigma .* randn(size(truthHeight));
valid = cellRange <= options.maxRange & isfinite(truthHeight);
measuredHeight = truthHeight + noise;
measuredHeight(~valid) = NaN;
interval = options.confidenceZ * sigma;
lower = measuredHeight - interval;
upper = measuredHeight + interval;
lower(~valid) = NaN;
upper(~valid) = NaN;

heightMap = struct();
heightMap.frame = "robot_centric_yaw_aligned";
heightMap.time = options.time;
heightMap.measurementTime = measurementTime;
heightMap.sampleIndex = sampleIndex;
heightMap.xVector = localVector;
heightMap.yVector = localVector;
heightMap.height = measuredHeight;
heightMap.variance = variance;
heightMap.sigma = sigma;
heightMap.lower = lower;
heightMap.upper = upper;
heightMap.valid = valid;
heightMap.resolution = options.resolution;
heightMap.radius = options.radius;
heightMap.robotPose = pose;
heightMap.updateRate = options.updateRate;
heightMap.latency = options.latency;

info = struct();
info.truthHeightAtCells = truthHeight;
info.noise = noise;
info.noiseSeed = noiseSeed;
info.cellRange = cellRange;
info.worldX = xWorld;
info.worldY = yWorld;
info.spec = struct('rangeNoiseStd', options.rangeNoiseStd, ...
    'distanceNoiseStd', options.distanceNoiseStd, ...
    'attitudeDriftStd', options.attitudeDriftStd, ...
    'maxRange', options.maxRange, 'confidenceZ', options.confidenceZ);
end

function pose = resolvePose(robotPose, measurementTime)
if isa(robotPose, 'function_handle')
    raw = robotPose(measurementTime);
else
    raw = robotPose;
end
if isnumeric(raw)
    values = raw(:).';
    names = ["x", "y", "z", "roll", "pitch", "yaw"];
    raw = struct();
    for k = 1:min(numel(values), numel(names))
        raw.(names(k)) = values(k);
    end
end
pose = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'roll', 0.0, 'pitch', 0.0, 'yaw', 0.0);
names = fieldnames(pose);
for k = 1:numel(names)
    if isstruct(raw) && isfield(raw, names{k}) && ~isempty(raw.(names{k}))
        pose.(names{k}) = raw.(names{k});
    end
end
end
