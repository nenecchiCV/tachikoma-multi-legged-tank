function out = slMultibodyControllerVector(in)
%SLMULTIBODYCONTROLLERVECTOR Controller wrapper using the multibody gains.
%   The variant selector is a bench-time persistent setting so parameter-set
%   A/B runs do not require editing the harness or this wrapper.
out = slControllerVectorCore(in, tachikomaMultibodyControllerVariant());
end
