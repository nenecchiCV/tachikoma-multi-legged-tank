function measVec = slSensorVector(in)
%SLSENSORVECTOR Vector-input wrapper for noisy frame sensor generation.

x = in(1:20);
u = in(21:26);
t = in(27);
dt = 0.0005;
p = tachikomaFrameParams();
stepSampleCount = round(1 / (p.stepSensorRate * dt));
stepSample = mod(round(t / dt), stepSampleCount) == 0;
[~, plantInfo] = framePlantDeriv(x, u, p);
meas = frameSensorModel(x, plantInfo, p, t, stepSample);
measVec = slPackFrameMeasurement(meas);
end
