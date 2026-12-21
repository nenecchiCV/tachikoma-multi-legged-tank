function [target, marginAtTarget, polygon] = supportPolygonTarget(contactsXY, margin)
%SUPPORTPOLYGONTARGET Maximum-margin interior point of a support polygon.
%   CONTACTSXY rows are the horizontal positions of the supporting contacts
%   in any gravity-aligned frame. The target is the Chebyshev center of the
%   polygon: the point whose clearance to the nearest edge is maximal, found
%   exactly by scanning the vertices of the lifted linear program
%   max r s.t. normal_i*x + r <= offset_i. The returned target keeps at least
%   MARGIN clearance whenever the polygon admits it; otherwise it is the best
%   available point and marginAtTarget reports the true clearance so the
%   caller can degrade gracefully.

if nargin < 2 || isempty(margin)
    margin = 0.03;
end
n = size(contactsXY, 1);
if n < 3
    error('supportPolygonTarget:tooFewContacts', 'A support polygon needs at least 3 contacts.');
end

order = convexOrder(contactsXY);
poly = contactsXY(order, :);
[normals, offsets] = polygonHalfPlanes(poly);

[target, maxClearance] = chebyshevCenterLp(normals, offsets);
if isempty(target)
    target = mean(poly, 1).';
    maxClearance = min(offsets - normals * target);
end
marginAtTarget = maxClearance;
polygon = struct('vertices', poly, 'normals', normals, 'offsets', offsets);
end

function order = convexOrder(xy)
centroid = mean(xy, 1);
angles = atan2(xy(:, 2) - centroid(2), xy(:, 1) - centroid(1));
[~, order] = sort(angles);
order = order(:).';
end

function [normals, offsets] = polygonHalfPlanes(poly)
% Inward unit normals n_k with the polygon described as n_k*x <= offset_k.
n = size(poly, 1);
normals = zeros(n, 2);
offsets = zeros(n, 1);
centroid = mean(poly, 1);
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
end

function [center, clearance] = chebyshevCenterLp(normals, offsets)
% Exact vertex scan of the small LP  max r  s.t.  n_i*x + r <= o_i.
% A vertex of the lifted (x, r) polytope in R^3 activates three constraints;
% pairs with degenerate triples are covered through any consistent third row.
n = size(normals, 1);
center = [];
bestR = -Inf;
combos = nchoosek(1:n, min(3, n));
for c = 1:size(combos, 1)
    rows = combos(c, :);
    A = [normals(rows, :), ones(numel(rows), 1)];
    if numel(rows) < 3 || cond(A) > 1e10
        continue;
    end
    sol = A \ offsets(rows);
    x = sol(1:2);
    r = sol(3);
    residual = normals * x + r - offsets;
    if all(residual <= 1e-9) && r > bestR
        bestR = r;
        center = x;
    end
end
clearance = bestR;
end
