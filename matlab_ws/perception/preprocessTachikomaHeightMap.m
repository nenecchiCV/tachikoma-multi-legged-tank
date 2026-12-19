function features = preprocessTachikomaHeightMap(heightMap, options)
%PREPROCESSTACHIKOMAHEIGHTMAP Compute footability and traversability layers.
%   Footability combines local slope, local roughness, distance from height
%   discontinuities, and height-estimate uncertainty. Plane segmentation is a
%   conservative connected-component partition of sufficiently footable cells;
%   it is intentionally a terrain preprocessing product rather than a control
%   decision.

arguments
    heightMap struct
    options.maxSlopeDeg (1, 1) double = 25.0
    options.maxRoughness (1, 1) double = 0.025
    options.edgeHeightThreshold (1, 1) double = 0.035
    options.minEdgeClearance (1, 1) double = 0.06
    options.maxHeightSigma (1, 1) double = 0.025
    options.roughnessWindow (1, 1) double = 0.10
    options.minPlaneFootability (1, 1) double = 0.55
end

z = heightMap.height;
valid = logical(heightMap.valid);
finiteValid = valid & isfinite(z);
if ~any(finiteValid(:))
    error('preprocessTachikomaHeightMap:noValidCells', 'Height map has no valid cells.');
end
fill = z;
fill(~finiteValid) = mean(z(finiteValid), 'omitnan');

res = heightMap.resolution;
[dzdx, dzdy] = gradient(fill, res);
slope = atan(hypot(dzdx, dzdy));
windowSamples = max(3, round(options.roughnessWindow / res));
if mod(windowSamples, 2) == 0
    windowSamples = windowSamples + 1;
end
meanZ = movmean(movmean(fill, windowSamples, 1), windowSamples, 2);
meanZ2 = movmean(movmean(fill.^2, windowSamples, 1), windowSamples, 2);
roughness = sqrt(max(meanZ2 - meanZ.^2, 0));

localMax = movmax(movmax(fill, 3, 1), 3, 2);
localMin = movmin(movmin(fill, 3, 1), 3, 2);
localHeightRange = localMax - localMin;
edgeMask = localHeightRange >= options.edgeHeightThreshold;
if exist('bwdist', 'file') == 2
    edgeDistance = bwdist(edgeMask) * res;
else
    edgeDistance = fallbackEdgeDistance(edgeMask, res);
end
edgeDistance(~isfinite(edgeDistance)) = heightMap.radius;
sigma = heightMap.sigma;

slopeLimit = deg2rad(options.maxSlopeDeg);
slopeScore = unitScore(1 - slope / max(slopeLimit, eps));
roughnessScore = unitScore(1 - roughness / max(options.maxRoughness, eps));
edgeScore = unitScore(edgeDistance / max(options.minEdgeClearance, eps));
uncertaintyScore = unitScore(1 - sigma / max(options.maxHeightSigma, eps));
footability = slopeScore .* roughnessScore .* edgeScore .* uncertaintyScore;
footability(~finiteValid) = 0.0;

traversableSlope = unitScore(1 - slope / max(deg2rad(1.5 * options.maxSlopeDeg), eps));
traversableRough = unitScore(1 - roughness / max(1.5 * options.maxRoughness, eps));
traversability = traversableSlope .* traversableRough .* edgeScore .* uncertaintyScore;
traversability(~finiteValid) = 0.0;

obstacleMask = ~finiteValid | slope > slopeLimit | edgeMask | ...
    sigma > options.maxHeightSigma;
planeInput = finiteValid & footability >= options.minPlaneFootability & ~edgeMask;
if exist('bwlabel', 'file') == 2
    planeLabels = bwlabel(planeInput, 4);
else
    planeLabels = fallbackConnectedComponents(planeInput);
end
planeLabels(~finiteValid) = 0;

features = struct();
features.frame = heightMap.frame;
features.xVector = heightMap.xVector;
features.yVector = heightMap.yVector;
features.resolution = res;
features.slope = slope;
features.slopeDeg = rad2deg(slope);
features.roughness = roughness;
features.edgeDistance = edgeDistance;
features.edgeMask = edgeMask;
features.footability = footability;
features.traversability = traversability;
features.obstacleMask = obstacleMask;
features.planeLabels = planeLabels;
features.valid = finiteValid;
features.scoreComponents = struct('slope', slopeScore, 'roughness', roughnessScore, ...
    'edge', edgeScore, 'uncertainty', uncertaintyScore);
features.parameters = options;
end

function score = unitScore(value)
score = min(max(value, 0.0), 1.0);
end

function distance = fallbackEdgeDistance(edgeMask, res)
distance = inf(size(edgeMask));
[rowsEdge, colsEdge] = find(edgeMask);
if isempty(rowsEdge)
    return;
end
[rows, cols] = ndgrid(1:size(edgeMask, 1), 1:size(edgeMask, 2));
for k = 1:numel(rowsEdge)
    d = hypot(rows - rowsEdge(k), cols - colsEdge(k)) * res;
    distance = min(distance, d);
end
end

function labels = fallbackConnectedComponents(mask)
labels = zeros(size(mask));
nextLabel = 0;
for r = 1:size(mask, 1)
    for c = 1:size(mask, 2)
        if ~mask(r, c) || labels(r, c) ~= 0
            continue;
        end
        nextLabel = nextLabel + 1;
        stack = [r, c];
        labels(r, c) = nextLabel;
        while ~isempty(stack)
            rc = stack(end, :);
            stack(end, :) = [];
            neighbors = [rc(1)-1, rc(2); rc(1)+1, rc(2); rc(1), rc(2)-1; rc(1), rc(2)+1];
            for n = 1:4
                nr = neighbors(n, 1);
                nc = neighbors(n, 2);
                if nr >= 1 && nr <= size(mask, 1) && nc >= 1 && nc <= size(mask, 2) && ...
                        mask(nr, nc) && labels(nr, nc) == 0
                    labels(nr, nc) = nextLabel;
                    stack(end+1, :) = [nr, nc]; %#ok<AGROW>
                end
            end
        end
    end
end
end
