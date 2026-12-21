function [projected, clearance, vertices] = projectIntoShrunkPolygon(point, contactsXY, margin)
%PROJECTINTOSHRUNKPOLYGON Closest feasible point inside a shrunk support polygon.
%   CONTACTSXY rows are the horizontal support-contact positions. The polygon
%   is shrunk inward by MARGIN; PROJECTED is the point inside the shrunk
%   polygon closest to POINT. If POINT is already inside, it is returned
%   unchanged, so the body is asked to sway only as much as static stability
%   strictly requires. CLEARANCE is the true signed clearance of PROJECTED to
%   the unshrunk polygon edges.

if nargin < 3 || isempty(margin)
    margin = 0.03;
end
centroid = mean(contactsXY, 1);
angles = atan2(contactsXY(:, 2) - centroid(2), contactsXY(:, 1) - centroid(1));
[~, order] = sort(angles);
poly = contactsXY(order, :);
n = size(poly, 1);

normals = zeros(n, 2);
offsets = zeros(n, 1);
edgeA = zeros(n, 2);
edgeB = zeros(n, 2);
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
    edgeA(k, :) = a;
    edgeB(k, :) = b;
end

p = point(:).';
signed = offsets - normals * p.';
if all(signed >= margin)
    projected = p;
else
    % Project onto each edge of the inward-offset polygon and keep the
    % closest candidate that satisfies all shrunk constraints.
    best = [];
    bestDist = Inf;
    shrunkVertices = offsetPolygonVertices(normals, offsets - margin);
    if ~isempty(shrunkVertices)
        nv = size(shrunkVertices, 1);
        for k = 1:nv
            a = shrunkVertices(k, :);
            b = shrunkVertices(mod(k, nv) + 1, :);
            cand = closestPointOnSegment(p, a, b);
            if all(offsets - normals * cand.' >= margin - 1e-9)
                d = norm(cand - p);
                if d < bestDist
                    bestDist = d;
                    best = cand;
                end
            end
        end
        for k = 1:nv
            cand = shrunkVertices(k, :);
            if all(offsets - normals * cand.' >= margin - 1e-9)
                d = norm(cand - p);
                if d < bestDist
                    bestDist = d;
                    best = cand;
                end
            end
        end
    end
    if isempty(best)
        [fallback, ~] = supportPolygonTarget(contactsXY, margin);
        best = fallback.';
    end
    projected = best;
end
clearance = min(offsets - normals * projected.');
vertices = poly;
end

function vertices = offsetPolygonVertices(normals, shrunkOffsets)
n = size(normals, 1);
vertices = zeros(0, 2);
for i = 1:n
    for j = i+1:n
        A = [normals(i, :); normals(j, :)];
        if abs(det(A)) < 1e-12
            continue;
        end
        x = (A \ [shrunkOffsets(i); shrunkOffsets(j)]).';
        if all(normals * x.' <= shrunkOffsets + 1e-9)
            vertices(end+1, :) = x; %#ok<AGROW>
        end
    end
end
end

function c = closestPointOnSegment(p, a, b)
ab = b - a;
len2 = max(dot(ab, ab), 1e-12);
t = min(max(dot(p - a, ab) / len2, 0), 1);
c = a + t * ab;
end
