function [position, velocity, acceleration] = bezierSwingTrajectory(liftoff, touchdown, apexHeight, progress, duration)
%BEZIERSWINGTRAJECTORY Cubic Bezier swing-foot path with guaranteed apex.
%   LIFTOFF and TOUCHDOWN are the world-frame end points, APEXHEIGHT the
%   cleared height the path must reach above the higher of the two endpoints
%   (foothold height plus step margin, issue #51). PROGRESS is the normalized
%   swing phase in [0, 1] and DURATION the swing time in seconds, so the
%   returned VELOCITY and ACCELERATION are physical. The two interior control
%   points are lifted so the curve peaks exactly at mid-stride; horizontal
%   motion is monotone in progress.

progress = min(max(progress, 0.0), 1.0);
p0 = liftoff(:).';
p2 = touchdown(:).';
apex = max(p0(3), p2(3)) + apexHeight;
% Interior control points: horizontally at 1/3 and 2/3, vertically high
% enough that the Bezier midpoint reaches the apex exactly. For a cubic
% Bezier z(0.5) = (z0 + z2)/8 + (3/8)(cz1 + cz2), so with symmetric control
% heights cz1 = cz2 = cz the apex condition gives cz below.
cz = (apex - (p0(3) + p2(3)) / 8.0) * 4.0 / 3.0;
c1 = [p0(1) + (p2(1) - p0(1)) / 3.0, p0(2) + (p2(2) - p0(2)) / 3.0, cz];
c2 = [p0(1) + 2.0 * (p2(1) - p0(1)) / 3.0, p0(2) + 2.0 * (p2(2) - p0(2)) / 3.0, cz];

s = progress;
u = 1.0 - s;
position = u.^3 .* p0 + 3 .* u.^2 .* s .* c1 + 3 .* u .* s.^2 .* c2 + s.^3 .* p2;

if nargin < 5 || isempty(duration) || duration <= 0
    duration = 1.0;
end
dposition = 3 .* u.^2 .* (c1 - p0) + 6 .* u .* s .* (c2 - c1) + 3 .* s.^2 .* (p2 - c2);
velocity = dposition ./ duration;
ddposition = 6 .* u .* (c2 - 2 .* c1 + p0) + 6 .* s .* (p2 - 2 .* c2 + c1);
acceleration = ddposition ./ duration.^2;

position = position.';
velocity = velocity.';
acceleration = acceleration.';
end
