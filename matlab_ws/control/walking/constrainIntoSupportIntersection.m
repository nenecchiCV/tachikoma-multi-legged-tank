function [projected, clearance] = constrainIntoSupportIntersection(point, polygonList, margin)
%CONSTRAININTOSUPPORTINTERSECTION Closest point inside intersected shrunk polygons.
%   POLYGONLIST is a cell array of support-contact sets (rows of xy). The
%   half-plane constraints of every polygon are concatenated and each shrunk
%   inward by MARGIN, so PROJECTED satisfies the static-stability clearance of
%   the current swing triangle and the upcoming one simultaneously. This is
%   what allows the body to pre-position for the next constraint while the
%   present swing is still in flight. CLEARANCE is the worst signed clearance
%   across all polygons. If the intersection is empty the current (first)
%   polygon alone is used as a fallback.

if ~iscell(polygonList)
    polygonList = {polygonList};
end

allNormals = zeros(0, 2);
allOffsets = zeros(0, 1);
perPolygon = cell(size(polygonList));
for p = 1:numel(polygonList)
    contactsXY = polygonList{p};
    centroid = mean(contactsXY, 1);
    angles = atan2(contactsXY(:, 2) - centroid(2), contactsXY(:, 1) - centroid(1));
    [~, order] = sort(angles);
    poly = contactsXY(order, :);
    n = size(poly, 1);
    normals = zeros(n, 2);
    offsets = zeros(n, 1);
    for k = 1:n
        a = poly(k, :);
        b = poly(mod(k, n) + 1, :);
        edge = b - a;
        normal = [edge(2), -edge(1)];
        normal = normal / max(norm(normal), 1e-12);
        midpoint = 0.5 * (a + b);
        if dot(normal, centroid - midpoint) > 0
            normal = -normal;
        end
        normals(k, :) = normal;
        offsets(k) = dot(normal, a);
    end
    perPolygon{p} = struct('normals', normals, 'offsets', offsets);
    allNormals = [allNormals; normals]; %#ok<AGROW>
    allOffsets = [allOffsets; offsets]; %#ok<AGROW>
end

p = point(:).';
shrunk = allOffsets - margin;

[projected, ok] = closestFeasiblePoint(p, allNormals, shrunk);
if ~ok && numel(polygonList) > 1
    first = perPolygon{1};
    [projected, ok] = closestFeasiblePoint(p, first.normals, first.offsets - margin);
end
if ~ok
    [fallback, ~] = supportPolygonTarget(polygonList{1}, margin);
    projected = fallback.';
end

clearance = Inf;
for q = 1:numel(perPolygon)
    pp = perPolygon{q};
    clearance = min(clearance, min(pp.offsets - pp.normals * projected.'));
end
end

function [best, ok] = closestFeasiblePoint(p, normals, shrunk)
%CLOSESTFEASIBLEPOINT Closest point satisfying normals*x <= shrunk.
signed = shrunk - normals * p.';
if all(signed >= 0)
    best = p;
    ok = true;
    return;
end

candidates = zeros(0, 2);
n = size(normals, 1);
for i = 1:n
    for j = i+1:n
        A = [normals(i, :); normals(j, :)];
        if abs(det(A)) < 1e-12
            continue;
        end
        x = (A \ [shrunk(i); shrunk(j)]).';
        if all(normals * x.' <= shrunk + 1e-9)
            candidates(end+1, :) = x; %#ok<AGROW>
        end
    end
end
% Edge-interior projections: project onto each single constraint line, then
% keep those that satisfy the rest. For nearly-degenerate intersections this
% recovers candidates the vertex scan misses.
for i = 1:n
    ni = normals(i, :);
    x = p + (shrunk(i) - dot(ni, p)) * ni;
    if all(normals * x.' <= shrunk + 1e-9)
        candidates(end+1, :) = x; %#ok<AGROW>
    end
end
if isempty(candidates)
    best = p;
    ok = false;
    return;
end
d = sum((candidates - p).^2, 2);
[~, idx] = min(d);
best = candidates(idx, :);
ok = true;
end
