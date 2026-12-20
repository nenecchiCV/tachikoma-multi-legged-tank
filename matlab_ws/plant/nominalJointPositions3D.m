function q = nominalJointPositions3D(skeleton)
%NOMINALJOINTPOSITIONS3D Encoder positions for the nominal four-leg stance.

if nargin < 1 || isempty(skeleton)
    skeleton = tachikomaSkeletonParams();
end
alpha = acos(skeleton.geometry.legRadialNominal / (2 * skeleton.geometry.thighLength));
q = [0, +alpha, -alpha; ...
     0, +alpha, -alpha; ...
     0, -alpha, +alpha; ...
     0, -alpha, +alpha];
end
