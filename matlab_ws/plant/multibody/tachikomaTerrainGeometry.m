function terrain = tachikomaTerrainGeometry(stepX, stepHeight, slopeAngleDeg)
%TACHIKOMATERRAINGEOMETRY Derived floor/step transforms for the 3-D plant.
%   Simulation coordinates are x-forward, y-up, z-right. The floor top plane
%   passes through the origin and rises toward +x by slopeAngleDeg. The step
%   block remains a horizontal self-height obstacle whose riser starts at
%   stepX; Stage-6 slope drive scenarios suppress the step by moving it far
%   downstream through stepX rather than by changing the floor model.

if nargin < 1 || isempty(stepX), stepX = 3.0; end
if nargin < 2 || isempty(stepHeight), stepHeight = 0.40; end
if nargin < 3 || isempty(slopeAngleDeg), slopeAngleDeg = 0.0; end

floorX0 = -2.0;
floorThickness = 0.10;
floorWidth = 2.00; % m; wide enough that oblique/lateral cases do not artifactually leave the step
floorLen = stepX - floorX0;
floorCenterX = floorX0 + 0.5 * floorLen;

theta = deg2rad(slopeAngleDeg);
ct = cos(theta);
st = sin(theta);
% Positive rotation about simulation z (body-right) carries the floor-local
% +x axis uphill toward world +x/+y. The local +y axis is the surface normal.
floorRotation = [ct, -st, 0.0; st, ct, 0.0; 0.0, 0.0, 1.0];
surfaceMidpoint = [floorCenterX, floorCenterX * tan(theta), 0.0];
surfaceNormal = floorRotation(:, 2).';
floorTranslation = surfaceMidpoint - 0.5 * floorThickness * surfaceNormal;
floorDimensions = [floorLen, floorThickness, floorWidth];

upperLen = 4.0;
upperThickness = stepHeight + floorThickness;
stepTranslation = [stepX + 0.5 * upperLen, ...
    stepHeight - 0.5 * upperThickness, 0.0];
stepDimensions = [upperLen, upperThickness, floorWidth];

terrain = struct();
terrain.stepX = stepX;
terrain.stepHeight = stepHeight;
terrain.slopeAngleDeg = slopeAngleDeg;
terrain.floorRotation = floorRotation;
terrain.floorTranslation = floorTranslation;
terrain.floorDimensions = floorDimensions;
terrain.stepTranslation = stepTranslation;
terrain.stepDimensions = stepDimensions;
end
