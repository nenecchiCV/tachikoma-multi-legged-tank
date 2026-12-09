function out = slMultibodyControllerVector(in)
%SLMULTIBODYCONTROLLERVECTOR Controller wrapper using the multibody gains.
%   Applies the wheel-traction pitch-moment feedforward and stronger pitch
%   damping that the planar multibody plant needs (see #28).
out = slControllerVectorCore(in, 'multibody');
end
