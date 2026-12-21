function plane = estimateLocalTerrainPlane(footWorld, contactProbability, options)
%ESTIMATELOCALTERRAINPLANE Weighted plane fit through the stance feet.
%   FOOTWORLD rows are the EKF foot-position states. CONTACTPROBABILITY
%   weights each foot so swinging feet do not corrupt the support plane.
%   The plane is the weighted least-squares fit z = a x + b y + c of the
%   feet with probability above the inclusion threshold, falling back to a
%   level plane at the weighted mean foot height when fewer than three feet
%   qualify (trot pairs cannot constrain a plane).

arguments
    footWorld double
    contactProbability (4, 1) double
    options.inclusionThreshold (1, 1) double = 0.5
    options.minPlaneFeet (1, 1) double = 3
end

weights = contactProbability(:);
weights(weights < options.inclusionThreshold) = 0.0;
included = weights > 0.0;

plane = struct();
plane.valid = false;
plane.normal = [0.0; 0.0; 1.0];
plane.offset = 0.0;
plane.inclinationDeg = 0.0;
plane.residualRms = 0.0;
plane.footCount = nnz(included);
plane.meanHeight = 0.0;

if ~any(included)
    return;
end
wsum = sum(weights);
meanHeight = sum(weights .* footWorld(:, 3)) / max(wsum, 1e-12);
plane.meanHeight = meanHeight;
plane.offset = meanHeight;

if nnz(included) < options.minPlaneFeet
    return;
end

xy = footWorld(included, 1:2);
z = footWorld(included, 3);
w = weights(included);
A = [xy, ones(nnz(included), 1)];
sw = sqrt(w);
Aw = A .* sw;
zw = z .* sw;
coeff = Aw \ zw;
a = coeff(1);
b = coeff(2);
c = coeff(3);

normal = [-a; -b; 1.0];
normal = normal / norm(normal);
residual = z - A * coeff;
plane.valid = true;
plane.normal = normal;
plane.offset = c;
plane.coefficients = coeff;
plane.inclinationDeg = rad2deg(acos(max(min(normal(3), 1.0), -1.0)));
plane.residualRms = sqrt(mean(residual.^2));
end
