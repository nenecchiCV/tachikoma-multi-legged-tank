function shapes = tachikomaTerrainSimscapeShapes(terrain)
%TACHIKOMATERRAINSIMSCAPESHAPES Convert terrain truth to contact-shape data.
%   The shape description is expressed in robot coordinates and is intended
%   to be converted once at the Simscape model boundary into simulation
%   coordinates x-forward/y-up/z-right. Heightfield noise maps one-to-one to
%   a Grid Surface z(x,y) lookup, while every discrete block maps to a Brick
%   Solid with finite vertical side faces. The same struct therefore carries
%   both pieces of contact geometry without diverging from terrain truth.

if ~isfield(terrain, 'heightMap') || ~isfield(terrain, 'blocks')
    error('tachikomaTerrainSimscapeShapes:invalidTerrain', ...
        'terrain must contain heightMap and blocks fields.');
end
hm = terrain.heightMap;
shapes = struct();
shapes.frame = "robot_xy_up";
shapes.simulationFrameTransformRobotToSim = [1, 0, 0; 0, 0, -1; 0, 1, 0];
shapes.gridSurface = struct( ...
    'xVector', hm.xVector, ...
    'yVector', hm.yVector, ...
    'z', hm.baseWithoutBlocks, ...
    'interpolation', "linear", ...
    'semantics', "smooth base heightfield only; discrete blocks remain bricks");
shapes.bricks = struct('center', {}, 'dimensions', {}, 'yawDeg', {}, 'top', {}, 'bottom', {});
for k = 1:numel(terrain.blocks)
    block = terrain.blocks(k);
    dimensions = [block.size(1), block.size(2), block.top - block.bottom];
    center = [block.center(1), block.center(2), 0.5 * (block.top + block.bottom)];
    brick = struct('center', center, 'dimensions', dimensions, ...
        'yawDeg', 0.0, 'top', block.top, 'bottom', block.bottom);
    shapes.bricks(end+1) = brick; %#ok<AGROW>
end
shapes.consistencyRule = "Grid Surface carries baseWithoutBlocks; Brick Solid tops are exact block truth.";
end
