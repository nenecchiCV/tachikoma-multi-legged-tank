function z = sampleTachikomaTerrainHeight(terrain, x, y)
%SAMPLETACHIKOMATERRAINHEIGHT Evaluate exact terrain truth height.
%   X/Y/Z use robot coordinates x-forward, y-left, z-up. The continuous base
%   noise is evaluated from its stored Fourier-mode representation rather
%   than by interpolating the display grid; axis-aligned block tops are then
%   applied exactly. Outside the generated noise region the sloped base plane
%   continues without noise.

if ~isfield(terrain, 'parameters') || ~isfield(terrain, 'noiseTerms')
    error('sampleTachikomaTerrainHeight:invalidTerrain', ...
        'terrain must be produced by generateTachikomaTerrain.');
end
x = double(x);
y = double(y);
if ~isequal(size(x), size(y))
    error('sampleTachikomaTerrainHeight:sizeMismatch', 'x and y must have the same size.');
end
p = terrain.parameters;
terms = terrain.noiseTerms;
z = p.baseHeight + tand(p.slopeAngleDeg) * x;
insideNoise = x >= min(p.xRange) & x <= max(p.xRange) & ...
    y >= min(p.yRange) & y <= max(p.yRange);
if any(insideNoise(:))
    meanOffset = 0.0;
    if isfield(terms, 'meanOffset')
        meanOffset = terms.meanOffset;
    end
    zNoise = zeros(size(x));
    for k = 1:numel(terms.weight)
        projection = cos(terms.direction(k)) * x + sin(terms.direction(k)) * y;
        zNoise = zNoise + terms.weight(k) * sin(2 * pi * projection / terms.wavelength(k) + terms.phase(k));
    end
    zNoise = zNoise - meanOffset;
    z(insideNoise) = z(insideNoise) + zNoise(insideNoise);
end
for k = 1:numel(terrain.blocks)
    block = terrain.blocks(k);
    insideBlock = abs(x - block.center(1)) <= 0.5 * block.size(1) & ...
        abs(y - block.center(2)) <= 0.5 * block.size(2);
    z(insideBlock) = max(z(insideBlock), block.top);
end
end
