function terrain = generateTachikomaTerrain(options)
%GENERATETACHIKOMATERRAIN Generate deterministic rough and block terrain.
%   The returned terrain is the single truth source for simulation contact
%   geometry, robot-centric height-map synthesis, and Isaac Lab export. The
%   public coordinates are robot coordinates: x forward, y left, z up.
%
%   Heightfield noise is bandlimited by construction: a fixed number of
%   sinusoidal modes is sampled around NOISEWAVELENGTH, then normalized so
%   the generated grid peak amplitude equals NOISEAMPLITUDE. Discrete blocks
%   are axis-aligned rectangular solids embedded slightly into the base
%   terrain so their vertical side faces remain part of the truth geometry.

if nargin < 1 || isempty(options)
    options = struct();
end
if ~isstruct(options)
    error('generateTachikomaTerrain:invalidOptions', 'options must be a struct.');
end
defaults = struct( ...
    'xRange', [-2.0, 6.0], 'yRange', [-1.5, 1.5], ...
    'gridResolution', 0.02, 'baseHeight', 0.0, 'slopeAngleDeg', 0.0, ...
    'noiseAmplitude', 0.0, 'noiseWavelength', 0.35, 'noiseSeed', 1, ...
    'blockHeight', 0.0, 'blockSize', [0.12, 0.12], 'blockDensity', 0.0, ...
    'blockSeed', 101, 'blockAreaX', [0.4, 5.5], 'blockAreaY', [-1.0, 1.0], ...
    'blockEmbedDepth', 0.05);
names = fieldnames(defaults);
for k = 1:numel(names)
    if ~isfield(options, names{k}) || isempty(options.(names{k}))
        options.(names{k}) = defaults.(names{k});
    end
end

if diff(options.xRange) <= 0 || diff(options.yRange) <= 0
    error('generateTachikomaTerrain:invalidRange', 'Terrain ranges must be increasing.');
end
if options.gridResolution <= 0
    error('generateTachikomaTerrain:invalidResolution', 'gridResolution must be positive.');
end
if options.noiseAmplitude < 0 || options.noiseWavelength <= 0 || options.blockDensity < 0
    error('generateTachikomaTerrain:invalidRoughnessParameter', ...
        'Noise amplitude/wavelength and block density must be nonnegative.');
end

xVector = options.xRange(1):options.gridResolution:options.xRange(2);
yVector = options.yRange(1):options.gridResolution:options.yRange(2);
if xVector(end) < options.xRange(2)
    xVector(end+1) = options.xRange(2); %#ok<AGROW>
end
if yVector(end) < options.yRange(2)
    yVector(end+1) = options.yRange(2); %#ok<AGROW>
end
[X, Y] = meshgrid(xVector, yVector);

nModes = 12;
rng(round(options.noiseSeed), 'twister');
modeWeight = randn(nModes, 1);
modeWavelength = options.noiseWavelength * (0.75 + 0.75 * rand(nModes, 1));
modeDirection = 2 * pi * rand(nModes, 1);
modePhase = 2 * pi * rand(nModes, 1);
rawNoise = evaluateNoiseModes(X, Y, modeWeight, modeWavelength, modeDirection, modePhase);
rawNoiseMean = mean(rawNoise(:));
rawNoise = rawNoise - rawNoiseMean;
noiseScale = max(abs(rawNoise(:)));
if noiseScale <= eps || options.noiseAmplitude == 0.0
    amplitudeScale = 0.0;
else
    amplitudeScale = options.noiseAmplitude / noiseScale;
end
modeWeight = amplitudeScale * modeWeight;
noiseTerms = struct('weight', modeWeight, 'wavelength', modeWavelength, ...
    'direction', modeDirection, 'phase', modePhase, ...
    'meanOffset', amplitudeScale * rawNoiseMean);

Zbase = options.baseHeight + tand(options.slopeAngleDeg) * X + ...
    evaluateNoiseModes(X, Y, modeWeight, modeWavelength, modeDirection, modePhase) - noiseTerms.meanOffset;
Z = Zbase;

areaX = diff(options.blockAreaX);
areaY = diff(options.blockAreaY);
if areaX < 0 || areaY < 0
    error('generateTachikomaTerrain:invalidBlockArea', 'Block placement ranges must be increasing.');
end
nBlocks = round(areaX * areaY * options.blockDensity);
rng(round(options.blockSeed), 'twister');
blocks = struct('center', {}, 'size', {}, 'bottom', {}, 'top', {}, 'height', {});
for k = 1:nBlocks
    cx = options.blockAreaX(1) + areaX * rand;
    cy = options.blockAreaY(1) + areaY * rand;
    sx = scalarOrRangeSample(options.blockSize(1));
    sy = scalarOrRangeSample(options.blockSize(2));
    h = scalarOrRangeSample(options.blockHeight);
    if h <= 0.0
        continue;
    end
    noiseAtCenter = evaluateNoiseModes(cx, cy, modeWeight, modeWavelength, modeDirection, modePhase) - noiseTerms.meanOffset;
    baseAtCenter = options.baseHeight + tand(options.slopeAngleDeg) * cx + noiseAtCenter;
    bottom = baseAtCenter - options.blockEmbedDepth;
    top = baseAtCenter + h;
    block = struct('center', [cx, cy], 'size', [sx, sy], ...
        'bottom', bottom, 'top', top, 'height', h);
    blocks(end+1) = block; %#ok<AGROW>
    inside = abs(X - cx) <= 0.5 * sx & abs(Y - cy) <= 0.5 * sy;
    Z(inside) = max(Z(inside), top);
end

heightMap = struct();
heightMap.frame = "robot_xy_up";
heightMap.xVector = xVector(:).';
heightMap.yVector = yVector(:).';
heightMap.z = Z;
heightMap.baseWithoutBlocks = Zbase;
heightMap.resolution = options.gridResolution;
heightMap.convention = "rows correspond to yVector, columns to xVector";

parameters = struct( ...
    'xRange', options.xRange, 'yRange', options.yRange, ...
    'gridResolution', options.gridResolution, 'baseHeight', options.baseHeight, ...
    'slopeAngleDeg', options.slopeAngleDeg, ...
    'noiseAmplitude', options.noiseAmplitude, 'noiseWavelength', options.noiseWavelength, ...
    'noiseSeed', round(options.noiseSeed), 'blockHeight', options.blockHeight, ...
    'blockSize', options.blockSize, 'blockDensity', options.blockDensity, ...
    'blockSeed', round(options.blockSeed), 'blockAreaX', options.blockAreaX, ...
    'blockAreaY', options.blockAreaY, 'blockEmbedDepth', options.blockEmbedDepth);

terrain = struct();
terrain.meta = struct('name', "tachikoma-terrain-v1", 'frame', "robot_xy_up", ...
    'noiseModes', nModes, 'createdBy', "generateTachikomaTerrain");
terrain.parameters = parameters;
terrain.heightMap = heightMap;
terrain.noiseTerms = noiseTerms;
terrain.blocks = blocks;
terrain.simscape = tachikomaTerrainSimscapeShapes(terrain);
terrain.isaacLab = struct( ...
    'format', "heightfield_plus_box_primitives", ...
    'horizontalScale', options.gridResolution, ...
    'verticalScale', 1.0, ...
    'heightfield', Z, ...
    'heightfieldRowAxis', "y-left", ...
    'heightfieldColumnAxis', "x-forward", ...
    'boxPrimitives', blocks);
end

function z = evaluateNoiseModes(x, y, weight, wavelength, direction, phase)
z = zeros(size(x));
for k = 1:numel(weight)
    if weight(k) == 0.0
        continue;
    end
    projection = cos(direction(k)) * x + sin(direction(k)) * y;
    z = z + weight(k) * sin(2 * pi * projection / wavelength(k) + phase(k));
end
end

function value = scalarOrRangeSample(spec)
if isnumeric(spec) && isscalar(spec)
    value = spec;
elseif isnumeric(spec) && numel(spec) == 2
    value = spec(1) + (spec(2) - spec(1)) * rand;
else
    error('generateTachikomaTerrain:invalidRangeParameter', ...
        'Numeric block parameters must be scalar or two-element ranges.');
end
end
