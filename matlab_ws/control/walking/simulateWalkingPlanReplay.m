function [planLog, planner] = simulateWalkingPlanReplay(options)
%SIMULATEWALKINGPLANREPLAY Kinematic replay bench of the online walking planner.
%   The bench integrates the planner open-loop: contacts commit exactly at the
%   planned positions when swings end, so it validates foothold selection,
%   gait scheduling, and the quasi-static body reference without swing or
%   stance execution dynamics. When a truth terrain is supplied the bench
%   simulates the robot-centric height-map pipeline every control tick, so the
%   planner only ever sees perception products, never the truth (W-01 signal
%   separation). The truth terrain is additionally used to place initial
%   contacts and to evaluate ground-truth foothold heights for reporting.

arguments
    options.velocityCommand (3, 1) double = [0.10; 0.0; 0.0]
    options.duration (1, 1) double = 8.0
    options.dt (1, 1) double = 0.01
    options.terrain struct = struct()
    options.useHeightMap (1, 1) logical = true
    options.gaitName string = "crawl"
    options.gaitOverrides struct = struct()
    options.plannerOptions struct = struct()
    options.heightMapOptions struct = struct()
    options.warmupMargin (1, 1) double = 2.0
end

if isempty(fieldnames(options.terrain))
    terrain = [];
    useMap = false;
else
    terrain = options.terrain;
    useMap = options.useHeightMap;
end

gait = tachikomaGaitParams(options.gaitName, options.gaitOverrides);
pairs = {'gait', gait};
overrideNames = fieldnames(options.plannerOptions);
for f = 1:numel(overrideNames)
    pairs = [pairs, {overrideNames{f}, options.plannerOptions.(overrideNames{f})}]; %#ok<AGROW>
end
planner = initWalkingPlanner(pairs{:});

% Initial contacts rest on the truth surface when a terrain is supplied.
if ~isempty(terrain)
    for leg = 1:4
        z = sampleTachikomaTerrainHeight(terrain, planner.contactsWorld(leg, 1), ...
            planner.contactsWorld(leg, 2));
        planner.contactsWorld(leg, 3) = z;
        planner.footholdTargets(leg, 3) = z;
        planner.swingLiftoff(leg, 3) = z;
    end
end

n = round(options.duration / options.dt);
input = struct('velocityCommand', options.velocityCommand(:), 'walking', true, ...
    'terrainFeatures', []);

planLog = struct();
planLog.time = zeros(n, 1);
planLog.bodyRefXY = zeros(n, 2);
planLog.bodyRefZ = zeros(n, 1);
planLog.bodyRefVelXY = zeros(n, 2);
planLog.stabilityTarget = zeros(n, 2);
planLog.supportMargin = zeros(n, 1);
planLog.swingMargin = zeros(n, 1);
planLog.activeConstraintLeg = zeros(n, 1);
planLog.swingLeg = zeros(n, 1);
planLog.contactsWorld = cell(n, 1);
planLog.yaw = zeros(n, 1);
planLog.terrainHeightAtReference = zeros(n, 1);
planLog.swinging = false(n, 1);

for k = 1:n
    t = (k - 1) * options.dt;
    if useMap
        robotPose = struct('x', planner.bodyRefXY(1), 'y', planner.bodyRefXY(2), ...
            'z', planner.bodyRefZ, 'roll', 0.0, 'pitch', 0.0, 'yaw', planner.yaw);
        mapPairs = {'time', t};
        mapNames = fieldnames(options.heightMapOptions);
        for f = 1:numel(mapNames)
            mapPairs = [mapPairs, {mapNames{f}, options.heightMapOptions.(mapNames{f})}]; %#ok<AGROW>
        end
        [heightMap, ~] = simulateTachikomaHeightMap(terrain, robotPose, mapPairs{:});
        features = preprocessTachikomaHeightMap(heightMap);
        features.height = heightMap.height;
        input.terrainFeatures = features;
    end
    [planner, out] = updateWalkingPlanner(planner, input, options.dt);

    planLog.time(k) = planner.time;
    planLog.bodyRefXY(k, :) = out.bodyRefXY.';
    planLog.bodyRefZ(k) = out.bodyRefZ;
    planLog.bodyRefVelXY(k, :) = out.bodyRefVelXY.';
    planLog.stabilityTarget(k, :) = out.stabilityTargetWorld.';
    planLog.supportMargin(k) = out.supportMargin;
    planLog.activeConstraintLeg(k) = out.activeConstraintLeg;
    sw = find(out.swingActive, 1);
    planLog.swinging(k) = ~isempty(sw);
    if isempty(sw)
        planLog.swingLeg(k) = 0;
        planLog.swingMargin(k) = NaN;
    else
        planLog.swingLeg(k) = sw;
        planLog.swingMargin(k) = out.supportMargin;
    end
    planLog.contactsWorld{k} = out.contactsWorld;
    planLog.yaw(k) = out.yaw;
    if ~isempty(terrain)
        planLog.terrainHeightAtReference(k) = sampleTachikomaTerrainHeight(terrain, ...
            out.bodyRefXY(1), out.bodyRefXY(2));
    end
end

planLog.footholdLog = planner.footholdLog;
planLog.supportPolygonAtSwing = supportPolygonsAtSwings(planLog);
if ~isempty(terrain)
    allX = [planLog.footholdLog(:, 3); planLog.bodyRefXY(:, 1)];
    allY = [planLog.footholdLog(:, 4); planLog.bodyRefXY(:, 2)];
    pad = 0.4;
    planLog.worldXRange = linspace(min(allX) - pad, max(allX) + pad, 120);
    planLog.worldYRange = linspace(min(allY) - pad, max(allY) + pad, 90);
else
    planLog.worldXRange = linspace(min(planLog.bodyRefXY(:, 1)) - 0.4, max(planLog.bodyRefXY(:, 1)) + 0.4, 120);
    planLog.worldYRange = linspace(min(planLog.bodyRefXY(:, 2)) - 0.4, max(planLog.bodyRefXY(:, 2)) + 0.4, 90);
end
planLog.terrain = terrain;
planLog.useHeightMap = useMap;
planLog.velocityCommand = options.velocityCommand(:);
planLog.warmupMargin = options.warmupMargin;

% Summary metrics over the post-warmup steady walking window.
steady = planLog.time >= options.warmupMargin;
swinging = steady & planLog.swinging;
planLog.metrics = struct();
planLog.metrics.minSwingMargin = min(planLog.swingMargin(swinging));
planLog.metrics.meanSwingMargin = mean(planLog.swingMargin(swinging), 'omitnan');
planLog.metrics.negativeSwingMarginCount = nnz(planLog.swingMargin(swinging) < 0);
planLog.metrics.stepCount = planner.stepCount;
planLog.metrics.averageForwardSpeed = planLog.bodyRefXY(end, 1) / planLog.time(end);
if ~isempty(terrain)
    fh = planLog.footholdLog;
    truthZ = sampleTachikomaTerrainHeight(terrain, fh(:, 3), fh(:, 4));
    planLog.metrics.meanFootholdHeightError = mean(abs(fh(:, 5) - truthZ), 'omitnan');
    planLog.metrics.maxFootholdHeightError = max(abs(fh(:, 5) - truthZ));
end
end

function polygons = supportPolygonsAtSwings(planLog)
transitions = diff(planLog.swingLeg) ~= 0;
swingStarts = transitions & planLog.swingLeg(2:end) > 0;
swingRows = find(swingStarts);
polygons = cell(0, 2);
for k = 1:numel(swingRows)
    row = swingRows(k) + 1;
    contacts = planLog.contactsWorld{row};
    excl = planLog.swingLeg(row);
    if excl < 1 || excl > 4
        continue;
    end
    mask = true(4, 1);
    mask(excl) = false;
    polygons(end+1, :) = {planLog.time(row), contacts(mask, 1:2)}; %#ok<AGROW>
end
end
