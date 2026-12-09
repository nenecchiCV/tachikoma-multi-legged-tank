function out = slControllerVector(in)
%SLCONTROLLERVECTOR Controller wrapper using the nominal frame-plant gains.
out = slControllerVectorCore(in, 'frame');
end
