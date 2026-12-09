function y = slPlanarMultibodyMeasurementVector(in)
%SLPLANARMULTIBODYMEASUREMENTVECTOR Simulink wrapper for measurement conversion.
%   in = [sens(W); time]. Output is the 21-element packed frame measurement.
v = in(1:end-1);
t = in(end);
meas = planarMultibodyMeasurement(v, t);
y = slPackFrameMeasurement(meas);
end
