function y = slPlanarMultibodyMeasurementVector(in)
%SLPLANARMULTIBODYMEASUREMENTVECTOR Simulink wrapper for measurement conversion.
%   in = [sens(57); time]. Output is the 21-element packed frame measurement.
v = in(1:57);
t = in(58);
meas = planarMultibodyMeasurement(v, t);
y = slPackFrameMeasurement(meas);
end
