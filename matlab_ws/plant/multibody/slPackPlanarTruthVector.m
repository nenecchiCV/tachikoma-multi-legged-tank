function z = slPackPlanarTruthVector(v)
%SLPACKPLANARTRUTHVECTOR Pack raw planar multibody data as TachikomaTruthBus fields.
%   The output is the concatenation of the 12 truth-bus elements in bus order.
%   Matrix elements are column-major so Reshape blocks can recover [4x3] and
%   [4x4] signals. Simulation x is forward, y is up, and z is lateral.

% Raw layout. body = [x xdot y ydot theta omega]
x = v(1); xd = v(2); y = v(3); yd = v(4); th = v(5); om = v(6);
footF = v(17:20); footR = v(21:24);
cf = reshape(v(25:36), 3, 4); % columns frontLower/frontStep/rearLower/rearStep
ft = reshape(v(58:69), 3, 4); % frictional forces, same column order
pairTau = v(37:42); % frontHip rearHip frontKnee rearKnee frontWheel rearWheel
pairPow = v(43:48);
lim = max(abs(v(49:54)), 1e-9);

bodyPosition = [x; 0; y];
bodyOrientationQuat = [cos(0.5*th); 0; -sin(0.5*th); 0];
bodyLinearVelocity = [xd; 0; yd];
bodyAngularVelocity = [0; -om; 0];

% Convert simulation [x yUp zLat] to robot/world [x yLat zUp].
fpf = [footF(1), 0, footF(2)];
fpr = [footR(1), 0, footR(2)];
fvf = [footF(3), 0, footF(4)];
fvr = [footR(3), 0, footR(4)];
footPosition = [fpf; fpf; fpr; fpr];
footVelocity = [fvf; fvf; fvr; fvr];

% Normal loads are vertical components summed over lower/step geometries and
% divided back into the two physical wheels represented by each lumped pair.
fnf = 0.5 * (cf(2,1) + cf(2,2));
fnr = 0.5 * (cf(2,3) + cf(2,4));
contactNormalForce = [fnf; fnf; fnr; fnr];

% Tangential loads are the sensed frictional force vectors summed over
% lower/step geometries and divided back into the two physical wheels
% represented by each lumped pair. Rows are robot-frame [x yLateral zUp].
ftf = 0.5 * [ft(1,1) + ft(1,2), ft(3,1) + ft(3,2), ft(2,1) + ft(2,2)];
ftr = 0.5 * [ft(1,3) + ft(1,4), ft(3,3) + ft(3,4), ft(2,3) + ft(2,4)];
contactTangentForce = [ftf; ftf; ftr; ftr];

% Step-block normal force vectors. They are vertical after top contact and
% horizontal during riser contact, so downstream evaluation can distinguish
% them using the vector components. Divide each pair force into two legs.
wf = 0.5 * [cf(1,2), cf(3,2), cf(2,2)];
wr = 0.5 * [cf(1,4), cf(3,4), cf(2,4)];
wallContactForce = [wf; wf; wr; wr];

% Columns are hipRoll/hipPitch/knee/wheel. Pair torques and powers are split
% evenly across the two physical actuators represented by the lumped pair.
tF = pairTau([1 3 5]) / 2;
tR = pairTau([2 4 6]) / 2;
actuatorTorque = zeros(4, 4);
actuatorTorque(:,2) = [tF(1); tF(1); tR(1); tR(1)];
actuatorTorque(:,3) = [tF(2); tF(2); tR(2); tR(2)];
actuatorTorque(:,4) = [tF(3); tF(3); tR(3); tR(3)];

satPair = pairTau ./ (2 * lim);
satF = satPair([1 3 5]);
satR = satPair([2 4 6]);
actuatorSaturation = zeros(4, 4);
actuatorSaturation(:,2) = [satF(1); satF(1); satR(1); satR(1)];
actuatorSaturation(:,3) = [satF(2); satF(2); satR(2); satR(2)];
actuatorSaturation(:,4) = [satF(3); satF(3); satR(3); satR(3)];

pF = pairPow([1 3 5]) / 2;
pR = pairPow([2 4 6]) / 2;
actuatorPower = zeros(4, 4);
actuatorPower(:,2) = [pF(1); pF(1); pR(1); pR(1)];
actuatorPower(:,3) = [pF(2); pF(2); pR(2); pR(2)];
actuatorPower(:,4) = [pF(3); pF(3); pR(3); pR(3)];

z = [bodyPosition; bodyOrientationQuat; bodyLinearVelocity; bodyAngularVelocity; ...
    footPosition(:); footVelocity(:); contactNormalForce; contactTangentForce(:); ...
    wallContactForce(:); actuatorTorque(:); actuatorSaturation(:); actuatorPower(:)];
end
