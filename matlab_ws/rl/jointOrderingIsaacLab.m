function mat = jointOrderingIsaacLab(direction)
%JOINTORDERINGISAACLAB Permutation matrix between joint orderings.
%   The Isaac Lab joint ordering groups by joint type across legs:
%     [FL_r FR_r RL_r RR_r FL_p FR_p RL_p RR_p FL_k FR_k RL_k RR_k]
%   The MATLAB 4x3 convention stores row-per-leg with columns
%   [roll, pitch, kneeAbsolute], flattened leg-major:
%     [FL_r FL_p FL_k FR_r FR_p FR_k RL_r RL_p RL_k RR_r RR_p RR_k]
%
%   DIRECTION 'matlabToIsaac' returns the 12x12 permutation P such that
%   isaacVector = P * matlabVector. DIRECTION 'isaacToMatlab' returns the
%   inverse permutation.

arguments
    direction (1, :) char {mustBeMember(direction, {'matlabToIsaac', 'isaacToMatlab'})} = 'matlabToIsaac'
end

% Isaac ordering: joint-type-major, then leg index within each type.
% legs: FL=1, FR=2, RL=3, RR=4. joints: roll=1, pitch=2, knee=3.
isaacIndex = zeros(12, 1);
for jointType = 1:3 % roll, pitch, knee
    for leg = 1:4
        isaacIdx = (jointType - 1) * 4 + leg;
        matlabIdx = (leg - 1) * 3 + jointType;
        isaacIndex(isaacIdx) = matlabIdx;
    end
end

mat = zeros(12);
for i = 1:12
    mat(i, isaacIndex(i)) = 1.0;
end

if strcmp(direction, 'isaacToMatlab')
    mat = mat.';
end
end
